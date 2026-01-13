#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node

import numpy as np
import yaml
import sys
import os


class MagEllipsoidCalib(Node):
    """
    楕円フィットによる磁気センサキャリブレーションノード。

    入力:
      - CSV (timestamp, mx, my, mz) のファイルパス
      - 出力 YAML のファイルパス

    処理:
      - CSV 読み込み
      - 楕円フィット（ハードアイアン + ソフトアイアン）
      - 補正品質の評価（補正後ノルムの std）
      - YAML に offset と softiron_matrix を保存
    """

    def __init__(self, csv_path: str, out_path: str):
        super().__init__('mag_ellipsoid_calib')

        self.csv_path = csv_path
        self.out_path = out_path

        self.get_logger().info(f'CSV input: {self.csv_path}')
        self.get_logger().info(f'YAML output: {self.out_path}')

        if not os.path.exists(self.csv_path):
            self.get_logger().error(f'CSV file not found: {self.csv_path}')
            rclpy.shutdown()
            return

        try:
            self.run_calibration()
        except Exception as e:
            self.get_logger().error(f'Calibration failed: {e}')
        finally:
            # このノードは一度きりの処理なので終了
            rclpy.shutdown()

    # ---- 楕円フィット本体 ----
    def fit_ellipsoid(self, data: np.ndarray):
        """
        data: N x 3 (mx, my, mz)

        一般二次曲面:
        A x^2 + B y^2 + C z^2 + 2D yz + 2E zx + 2F xy + 2G x + 2H y + 2I z + J = 0
        を最小二乗でフィットし、
        中心ベクトル b, 球への線形変換 A_corr を求める。

        補正式:
          m_corrected = A_corr @ (m_raw - b)
        """

        # ---- 数値安定性向上のために中心化 ----
        mean = np.mean(data, axis=0)
        data_centered = data - mean

        x = data_centered[:, 0]
        y = data_centered[:, 1]
        z = data_centered[:, 2]

        # デザイン行列 D を構成
        D = np.column_stack([
            x * x,
            y * y,
            z * z,
            2 * y * z,
            2 * z * x,
            2 * x * y,
            2 * x,
            2 * y,
            2 * z,
            np.ones_like(x)
        ])

        # SVD による最小二乗解
        _, _, V = np.linalg.svd(D, full_matrices=False)
        v = V[-1, :]  # 最小特異値に対応するベクトル

        A, B, C, Dyz, Dzx, Dxy, G, H, I, J = v

        # 4x4 の対称行列 Q を構成
        Q = np.array([
            [A,   Dxy, Dzx, G],
            [Dxy, B,   Dyz, H],
            [Dzx, Dyz, C,   I],
            [G,   H,   I,   J]
        ])

        # 上左 3x3 ブロック
        Q3 = Q[0:3, 0:3]

        # 中心ベクトル b' を求める（中心化後座標系）
        # Q3 * b' + [G, H, I]^T = 0 → b' = -Q3^{-1} * [G, H, I]^T
        # ただし数値安定性のため solve を利用
        b_prime = -np.linalg.solve(Q3, v[6:9])  # G, H, I

        # 元の座標系での中心 b = b' + mean
        b = b_prime + mean

        # 平行移動行列 T を構成（元の座標系での中心 b を使用）
        T = np.eye(4)
        T[3, 0:3] = b

        # 中心を原点に移した Qc
        Qc = T.T.dot(Q).dot(T)

        # 原点周りの 3x3 とスカラー項
        Q3c = Qc[0:3, 0:3]
        k = -Qc[3, 3]

        if k <= 0:
            self.get_logger().warn(
                f'k is non-positive (k={k}). Calibration may be unstable.'
            )

        # 球への線形変換を求めるため固有分解
        eigvals, eigvecs = np.linalg.eigh(Q3c / k)

        if np.any(eigvals <= 0):
            self.get_logger().warn(
                f'Negative eigenvalues detected: {eigvals}. Calibration may be unstable.'
            )

        # スケーリング行列
        D_sqrt = np.diag(1.0 / np.sqrt(eigvals))

        # 補正行列 A_corr
        # m_corrected = A_corr @ (m_raw - b)
        A_corr = D_sqrt.dot(eigvecs.T)

        return b, A_corr

    def run_calibration(self):
        # ---- CSV 読み込み ----
        self.get_logger().info('Loading CSV data...')

        # CSV: timestamp, mx, my, mz を想定
        raw = np.loadtxt(self.csv_path, delimiter=',', skiprows=1)

        if raw.shape[1] == 4:
            # t, mx, my, mz
            data = raw[:, 1:4]
        elif raw.shape[1] == 3:
            # mx, my, mz のみ
            data = raw[:, 0:3]
        else:
            raise RuntimeError(
                f'Unexpected CSV format. Expected 3 or 4 columns, got {raw.shape[1]}'
            )

        n_samples = data.shape[0]
        self.get_logger().info(f'Loaded {n_samples} samples.')

        if n_samples < 50:
            self.get_logger().warn('Too few samples. Calibration may be unreliable.')

        # ---- 楕円フィット ----
        self.get_logger().info('Fitting ellipsoid...')
        offset, A_corr = self.fit_ellipsoid(data)

        self.get_logger().info(f'Offset (hard iron): {offset}')
        self.get_logger().info('Correction matrix (soft iron):')
        self.get_logger().info('\n' + '\n'.join([str(row) for row in A_corr]))

        # ---- 補正後データの品質評価 ----
        self.get_logger().info('Evaluating calibration quality...')

        # 補正後データを計算
        data_corr = (A_corr @ (data.T - offset.reshape(3, 1))).T
        norms = np.linalg.norm(data_corr, axis=1)

        mean_norm = norms.mean()
        std_norm = norms.std()

        self.get_logger().info(f'Mean |m_corrected|: {mean_norm:.6f}')
        self.get_logger().info(f'Std  |m_corrected|: {std_norm:.6f}')

        # 目安として std が小さいほど良い（例: < 0.5）
        if std_norm > 0.5:
            self.get_logger().warn(
                f'Std of corrected norms is relatively large ({std_norm:.3f}). '
                'Consider re-calibration with better coverage of orientations.'
            )

        # ---- YAML に保存 ----
        calib = {
            'magnetometer': {
                'offset': offset.tolist(),
                'softiron_matrix': A_corr.tolist()
            }
        }

        out_dir = os.path.dirname(self.out_path)
        if out_dir and not os.path.exists(out_dir):
            os.makedirs(out_dir, exist_ok=True)

        with open(self.out_path, 'w') as f:
            yaml.dump(calib, f)

        self.get_logger().info(f'Saved calibration to {self.out_path}')
        self.get_logger().info('Calibration finished.')


def main(args=None):
    rclpy.init(args=args)

    # コマンドライン引数で CSV と YAML を指定
    argv = sys.argv
    if len(argv) < 3:
        print("Usage: ros2 run <package> mag_ellipsoid_calib"
              " <mag_raw.csv> <output.yaml>")
        rclpy.shutdown()
        return

    csv_path = argv[1]
    out_path = argv[2]

    node = MagEllipsoidCalib(csv_path, out_path)
    # このノードはコンストラクタ内で処理して shutdown まで行うので spin は不要


if __name__ == '__main__':
    main()
