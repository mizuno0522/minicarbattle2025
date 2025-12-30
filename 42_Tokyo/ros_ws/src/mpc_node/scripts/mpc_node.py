#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from your_package.msg import WallState

import osqp
from scipy import sparse


class MPCNode(Node):
    """
    壁追従用 MPC ノード。
    入力:
      - /wall_state: e_y, e_theta
      - /cmd_vel_raw: v_ref（linear.x）/ ω_ref（unused or optional）
    出力:
      - /cmd_vel: v = v_ref, ω = ω_mpc（MPC で最適化）
    """

    def __init__(self):
        super().__init__('mpc_node')

        # パラメータ
        self.declare_parameter('dt', 0.05)
        self.declare_parameter('N', 15)            # ホライゾン長
        self.declare_parameter('q_y', 10.0)        # e_y の重み
        self.declare_parameter('q_theta', 1.0)     # e_theta の重み
        self.declare_parameter('r_omega', 0.1)     # ω の重み
        self.declare_parameter('omega_max', 1.5)   # |ω| <= omega_max
        self.declare_parameter('v_min', 0.0)
        self.declare_parameter('v_max', 0.8)

        self.dt = self.get_parameter('dt').value
        self.N = self.get_parameter('N').value
        self.q_y = self.get_parameter('q_y').value
        self.q_theta = self.get_parameter('q_theta').value
        self.r_omega = self.get_parameter('r_omega').value
        self.omega_max = self.get_parameter('omega_max').value
        self.v_min = self.get_parameter('v_min').value
        self.v_max = self.get_parameter('v_max').value

        # 状態保持
        self.e_y = 0.0
        self.e_theta = 0.0
        self.wall_state_valid = False

        self.v_ref = 0.0
        self.cmd_raw_valid = False

        # OSQP 用の構造（P, A は固定構造なので事前生成）
        self.osqp_prob = None
        self.P = None
        self.q = None
        self.A = None
        self.l = None
        self.u = None

        # 購読・配信
        self.create_subscription(WallState, '/wall_state', self.wall_state_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_raw', self.cmd_raw_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

        # タイマー（MPC 更新）
        self.timer = self.create_timer(self.dt, self.update)

        self.get_logger().info("MPCNode started (single-input ω MPC).")

    # =========================================================
    # コールバック
    # =========================================================
    def wall_state_cb(self, msg: WallState):
        self.e_y = msg.e_y
        self.e_theta = msg.e_theta
        self.wall_state_valid = True

    def cmd_raw_cb(self, msg: Twist):
        # 並進速度は PathNode が決める
        v = msg.linear.x
        # クランプしておく
        self.v_ref = max(self.v_min, min(self.v_max, v))
        self.cmd_raw_valid = True

    # =========================================================
    # MPC 更新
    # =========================================================
    def update(self):
        if not (self.wall_state_valid and self.cmd_raw_valid):
            return

        # 現在の状態
        x0 = np.array([self.e_y, self.e_theta])

        # 速度 v_ref に応じて A, B を更新
        A, B = self.get_system_matrices(self.v_ref)

        # OSQP 問題が未構築 or サイズ変更が必要な場合は再構築
        if self.osqp_prob is None:
            self.build_osqp_problem(A, B)
        else:
            # A, B が変わるので、制約行列の該当部分を更新する必要がある
            self.update_dynamics_in_A(A, B)

        # 線形項 q を更新（x0 に依存）
        self.update_q(x0)

        # 初期状態制約を更新（l, u の一部）
        self.update_initial_state_constraint(x0)

        # 解く
        res = self.osqp_prob.solve()
        if res.info.status_val not in [osqp.constant('OSQP_SOLVED'),
                                       osqp.constant('OSQP_SOLVED_INACCURATE')]:
            self.get_logger().warn(f"OSQP failed: {res.info.status}")
            # フォールバック：ω=0
            omega_cmd = 0.0
        else:
            # 解ベクトル z = [x(0),...,x(N), u(0),...,u(N-1)]
            z = res.x
            # 最初の入力 u(0) を取り出し
            # 状態は (N+1)*2 次元、入力は N 次元 → u(0) はインデックス 2*(N+1)
            idx_u0 = 2 * (self.N + 1)
            omega_cmd = z[idx_u0]

        # /cmd_vel を publish
        cmd = Twist()
        cmd.linear.x = self.v_ref
        cmd.angular.z = float(omega_cmd)
        self.pub_cmd.publish(cmd)

    # =========================================================
    # システム行列
    # =========================================================
    def get_system_matrices(self, v):
        """
        連続モデル:
            dot(e_y)     = -v * e_theta
            dot(e_theta) = omega
        離散化（前進オイラー）:
            x_{k+1} = A x_k + B u_k
        """
        dt = self.dt
        A = np.array([
            [1.0, -v * dt],
            [0.0, 1.0]
        ])
        B = np.array([
            [0.0],
            [dt]
        ])
        return A, B

    # =========================================================
    # OSQP 問題構築
    # =========================================================
    def build_osqp_problem(self, A, B):
        """
        QP 変数:
          z = [x_0, x_1, ..., x_N, u_0, ..., u_{N-1}]
          各 x_k ∈ R^2, 各 u_k ∈ R

        コスト:
          sum_{k=0}^{N}   x_k^T Q x_k
          + sum_{k=0}^{N-1} u_k^T R u_k

        制約:
          x_0 = x_initial
          x_{k+1} = A x_k + B u_k
          -ω_max <= u_k <= ω_max
        """
        n_x = 2
        n_u = 1
        N = self.N

        # 次元
        n_z = n_x * (N + 1) + n_u * N  # 状態(N+1) + 入力(N)

        # ---- コスト行列 P ----
        Q = np.diag([self.q_y, self.q_theta])
        R = np.array([[self.r_omega]])

        P_x = sparse.kron(sparse.eye(N + 1), sparse.csc_matrix(Q))
        P_u = sparse.kron(sparse.eye(N), sparse.csc_matrix(R))
        P = sparse.block_diag([P_x, P_u]).tocsc()
        self.P = P

        # 線形項 q（初期状態依存なので後で更新）
        self.q = np.zeros(n_z)

        # ---- 制約行列 Aeq, Aleq ----
        # 1. 初期状態制約: x_0 = x0
        # 2. ダイナミクス制約: x_{k+1} - A x_k - B u_k = 0
        # 3. 入力制約: -ω_max <= u_k <= ω_max

        # 初期状態 + ダイナミクスで (N+1)*n_x 行（ただし x_0, ..., x_N に対する等式）
        # ただし初期状態は n_x 行、ダイナミクスは N * n_x 行

        rows = []
        cols = []
        data = []

        # 等式制約の数
        n_eq = n_x * (N + 1)  # x_0 の式 + 各 k のダイナミクス

        # --- 1. 初期状態制約: x_0 - x0 = 0
        # x_0 は z の先頭2要素
        for i in range(n_x):
            # 行インデックス
            row = i
            # 列インデックス (x_0 の i 番目 → i)
            col = i
            rows.append(row)
            cols.append(col)
            data.append(1.0)

        # --- 2. ダイナミクス制約: x_{k+1} - A x_k - B u_k = 0
        # k = 0,...,N-1
        for k in range(N):
            for i in range(n_x):
                row = n_x + k * n_x + i  # 初期状態 n_x 行のあと
                # x_{k+1} の項
                col_xkp1 = n_x * (k + 1) + i
                rows.append(row)
                cols.append(col_xkp1)
                data.append(1.0)
                # -A x_k の項
                for j in range(n_x):
                    col_xk = n_x * k + j
                    a_ij = -A[i, j]
                    if abs(a_ij) > 1e-12:
                        rows.append(row)
                        cols.append(col_xk)
                        data.append(a_ij)
                # -B u_k の項（u ブロックは x ブロックの後）
                col_uk = n_x * (N + 1) + k * n_u
                b_i = -B[i, 0]
                if abs(b_i) > 1e-12:
                    rows.append(row)
                    cols.append(col_uk)
                    data.append(b_i)

        A_eq = sparse.coo_matrix((data, (rows, cols)), shape=(n_eq, n_z)).tocsc()

        # --- 3. 入力制約: -ω_max <= u_k <= ω_max
        # u 部分だけを取り出す選択行列
        rows_ineq = []
        cols_ineq = []
        data_ineq = []
        for k in range(N):
            row = k
            col = n_x * (N + 1) + k  # u_k
            rows_ineq.append(row)
            cols_ineq.append(col)
            data_ineq.append(1.0)

        A_ineq = sparse.coo_matrix((data_ineq, (rows_ineq, cols_ineq)), shape=(N, n_z)).tocsc()

        # A 行列（等式と不等式をまとめる）
        A = sparse.vstack([A_eq, A_ineq]).tocsc()
        self.A = A

        # l, u（後で初期状態 x0 に応じて更新）
        l = np.zeros(n_eq + N)
        u = np.zeros(n_eq + N)

        # 入力制約部分
        l[n_eq:] = -self.omega_max
        u[n_eq:] = self.omega_max

        self.l = l
        self.u = u

        # OSQP セットアップ
        prob = osqp.OSQP()
        prob.setup(P=P, q=self.q, A=A, l=l, u=u, verbose=False)
        self.osqp_prob = prob

        # dynamics 更新用に A_eq のどこが dynamics 部分か覚えておく
        self.n_x = n_x
        self.n_u = n_u
        self.n_z = n_z
        self.n_eq = n_eq

    # =========================================================
    # OSQP 行列の更新
    # =========================================================
    def update_q(self, x0):
        """
        今回は状態目標が 0 なので、q は常に 0。
        将来「目標 e_y_ref, e_theta_ref」を入れるならここで反映。
        """
        # ここでは何もしないが、構造的に残しておく
        self.q[:] = 0.0
        self.osqp_prob.update(q=self.q)

    def update_initial_state_constraint(self, x0):
        """
        初期状態制約 x_0 = x0 を l, u に反映。
        l[0:2] = u[0:2] = x0
        """
        l = self.l.copy()
        u = self.u.copy()
        l[0:self.n_x] = x0
        u[0:self.n_x] = x0
        self.l = l
        self.u = u
        self.osqp_prob.update(l=l, u=u)

    def update_dynamics_in_A(self, A, B):
        """
        v_ref が変わると A, B が変わるので、
        ダイナミクス制約部分の係数を更新する。
        （A_eq のうち、x_{k+1} - A x_k - B u_k = 0 の係数）
        実装簡略化のため、ここでは一度 A 全体を再構築してもいいが、
        パフォーマンスを気にするならここをちゃんと更新する。
        ここでは簡潔さより「分かりやすさ」を優先して、再構築する。
        """
        N = self.N
        n_x = self.n_x
        n_u = self.n_u
        n_z = self.n_z
        n_eq = self.n_eq

        rows = []
        cols = []
        data = []

        # --- 初期状態制約（x_0）: x_0 の係数は常に I
        for i in range(n_x):
            row = i
            col = i
            rows.append(row)
            cols.append(col)
            data.append(1.0)

        # --- ダイナミクス制約
        for k in range(N):
            for i in range(n_x):
                row = n_x + k * n_x + i
                # x_{k+1}
                col_xkp1 = n_x * (k + 1) + i
                rows.append(row)
                cols.append(col_xkp1)
                data.append(1.0)
                # -A x_k
                for j in range(n_x):
                    col_xk = n_x * k + j
                    a_ij = -A[i, j]
                    if abs(a_ij) > 1e-12:
                        rows.append(row)
                        cols.append(col_xk)
                        data.append(a_ij)
                # -B u_k
                col_uk = n_x * (N + 1) + k * n_u
                b_i = -B[i, 0]
                if abs(b_i) > 1e-12:
                    rows.append(row)
                    cols.append(col_uk)
                    data.append(b_i)

        A_eq = sparse.coo_matrix((data, (rows, cols)), shape=(n_eq, n_z)).tocsc()

        # 既存の A（等式 + 不等式）から書き換え
        # A_eq は先頭 n_eq 行なので、そこだけ差し替え
        A_old = self.A
        A_new = sparse.vstack([A_eq, A_old[n_eq:, :]]).tocsc()
        self.A = A_new
        self.osqp_prob.update(A=A_new)


def main(args=None):
    rclpy.init(args=args)
    node = MPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
