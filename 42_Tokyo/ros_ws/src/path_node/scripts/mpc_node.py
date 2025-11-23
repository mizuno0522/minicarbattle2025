#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray, Bool
import numpy as np
import cvxpy as cp
import cv2
from cv_bridge import CvBridge

class MPCNode(Node):
    def __init__(self):
        super().__init__('mpc_node')

        # Parameters
        self.dt = 0.05
        self.N = 10
        self.v_set = 0.5
        self.stop_buffer = 0.5
        self.wheelbase = 0.26
        self.steer_lim = np.deg2rad(30.0)

        # State
        self.e_y = 0.0
        self.e_psi = 0.0
        self.yaw_rate = 0.0
        self.obstacle_dist = np.inf
        self.running = False
        self.u_prev = np.array([0.0])  # delta only

        # ROS I/O
        self.sub_lane = self.create_subscription(Float32MultiArray, '/lane_state', self.on_lane, 10)
        self.sub_run  = self.create_subscription(Bool, '/run', self.on_run, 10)
        self.pub_cmd  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_debug = self.create_publisher(Float32MultiArray, '/mpc_debug', 10)

        self.timer = self.create_timer(self.dt, self.control_step)
        self.get_logger().info('SimpleMPCNode started.')

    def on_lane(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            H, W = img.shape
            cx = W // 2
            cy = H // 2

            # lane centerline (簡易: 各行の白ピクセル平均)
            ys, xs = np.where(img > 0)
            if len(xs) > 0:
                mean_x = np.mean(xs)
                mean_y = np.mean(ys)
                # 横ずれ: 画像中心との差をメートル換算
                self.e_y = (mean_x - cx) * 0.05  # grid_resolutionに合わせる
                # 角度誤差: 中心線の傾き
                coeffs = np.polyfit(ys, xs, 1)
                slope = coeffs[0]
                self.e_psi = np.arctan(slope)  # heading error
            else:
                self.e_y = 0.0
                self.e_psi = 0.0

            # 障害物距離: 前方方向で最初に黒になるまでの距離
            forward_line = img[0:cy, cx]
            free_len = np.sum(forward_line > 0)
            self.obstacle_dist = free_len * 0.05  # grid_resolutionに合わせる

        except Exception as e:
            self.get_logger().warn(f'Lane processing failed: {e}')

    def on_run(self, msg: Bool):
        self.running = msg.data
        tw = Twist()
        if self.running:
            self.get_logger().info("Run = True → MPC loop activated.")
            tw.linear.x  = 0.2
            tw.angular.z = 0
        else:
            self.get_logger().info("Run = False → MPC loop halted.")
            tw.linear.x = 0.0
            tw.angular.z = 0.0
        self.pub_cmd.publish(tw)
        
    def build_AB(self, v):
        dt = self.dt
        L = self.wheelbase
        A = np.array([
            [1.0, dt*v, 0.0],
            [0.0, 1.0, dt],
            [0.0, 0.0, 1.0],
        ])
        B = np.array([
            [0.0],
            [0.0],
            [dt*(v/L)],
        ])
        return A, B

    def control_step(self):
        if not self.running:
            return
        # Stop if obstacle too close
        if np.isfinite(self.obstacle_dist) and self.obstacle_dist <= self.stop_buffer:
            v_cmd = 0.0
            delta_cmd = 0.0
        else:
            v_cmd = self.v_set
            A, B = self.build_AB(v_cmd)
            N = self.N
            x = cp.Variable((3, N+1))
            u = cp.Variable((1, N))
            cost = 0
            constraints = []
            x0 = np.array([self.e_y, self.e_psi, self.yaw_rate])
            constraints += [x[:,0] == x0]
            for k in range(N):
                constraints += [x[:,k+1] == A @ x[:,k] + B @ u[:,k]]
                constraints += [cp.abs(u[0,k]) <= self.steer_lim]
                cost += 10.0*cp.square(x[0,k]) + 5.0*cp.square(x[1,k]) + 1.0*cp.square(x[2,k])
            prob = cp.Problem(cp.Minimize(cost), constraints)
            try:
                prob.solve(solver=cp.OSQP, warm_start=True)
            except Exception as e:
                self.get_logger().warn(f'MPC solve failed: {e}')
                return
            if u.value is None:
                return
            delta_cmd = float(np.clip(u.value[0,0], -self.steer_lim, self.steer_lim))
        # Publish command
        tw = Twist()
        tw.linear.x = v_cmd
        tw.angular.z = (v_cmd/self.wheelbase)*delta_cmd  # yaw rate command
        self.pub_cmd.publish(tw)
        # Debug output
        dbg = Float32MultiArray()
        dbg.data = [
            float(self.e_y),          # 入力: lateral_error
            float(self.e_psi),        # 入力: heading_error
            float(self.obstacle_dist),# 入力: obstacle_dist
            float(delta_cmd),         # 出力: steering command
            float(v_cmd)              # 出力: velocity command
        ]
        self.pub_debug.publish(dbg)

def main():
    rclpy.init()
    node = MPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
