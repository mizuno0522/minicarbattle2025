#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
import numpy as np
import cvxpy as cp

class MPCControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller_node')

        # Horizon and dt
        self.N = self.declare_parameter('horizon', 15).get_parameter_value().integer_value
        self.dt = self.declare_parameter('dt', 0.05).get_parameter_value().double_value

        # Cost weights
        self.w_e_y   = self.declare_parameter('w_e_y', 10.0).get_parameter_value().double_value
        self.w_e_psi = self.declare_parameter('w_e_psi', 5.0).get_parameter_value().double_value
        self.w_v_err = self.declare_parameter('w_v_err', 3.0).get_parameter_value().double_value
        self.w_r     = self.declare_parameter('w_r', 1.0).get_parameter_value().double_value
        self.w_du    = self.declare_parameter('w_du', 0.5).get_parameter_value().double_value

        # Actuator limits
        self.steer_lim = self.declare_parameter('steer_lim', np.deg2rad(30.0)).get_parameter_value().double_value
        self.steer_rate_lim = self.declare_parameter('steer_rate_lim', np.deg2rad(120.0)).get_parameter_value().double_value
        self.v_max = self.declare_parameter('v_max', 2.0).get_parameter_value().double_value
        self.a_max = self.declare_parameter('a_max', 1.5).get_parameter_value().double_value
        self.v_min = self.declare_parameter('v_min', 0.0).get_parameter_value().double_value

        # Vehicle param (simple bicycle linearization around current v)
        self.wheelbase = self.declare_parameter('wheelbase', 0.26).get_parameter_value().double_value

        # Curvature–speed coupling
        self.kappa_speed_coeff = self.declare_parameter('kappa_speed_coeff', 3.0).get_parameter_value().double_value
        # Obstacle safety speed cap
        self.obs_buffer = self.declare_parameter('obs_buffer', 0.6).get_parameter_value().double_value

        # Internal state
        self.lateral_error = 0.0
        self.heading_error = 0.0
        self.curvature     = 0.0
        self.obstacle_dist = np.inf

        self.v_current = 0.0
        self.yaw_rate   = 0.0
        self.u_prev = np.array([0.0, 0.0])  # [steer, throttle]

        # ROS I/O
        self.sub_lane = self.create_subscription(Float32MultiArray, '/lane_state', self.on_lane, 10)
        self.sub_odom = self.create_subscription(Odometry, '/fuse_odom', self.on_odom, 20)
        self.pub_cmd  = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(self.dt, self.control_step)
        self.get_logger().info('MPCControllerNode started.')

    def on_lane(self, msg: Float32MultiArray):
        d = msg.data
        if len(d) >= 4:
            self.lateral_error, self.heading_error, self.curvature, self.obstacle_dist = d

    def on_odom(self, msg: Odometry):
        self.v_current = msg.twist.twist.linear.x
        self.yaw_rate  = msg.twist.twist.angular.z

    def build_linearized_matrices(self, v):
        """
        Discrete linearized model around current v.
        State x = [e_y, e_psi, v, r]^T
        Input u = [delta, a]^T (steer angle, longitudinal acceleration proxy)
        Simple approximations:
        e_y(k+1)   = e_y(k) + dt*(v*e_psi)
        e_psi(k+1) = e_psi(k) + dt*(r)
        v(k+1)     = v(k) + dt*(a)
        r(k+1)     = r(k) + dt*( (v/wheelbase)*delta )
        """
        dt = self.dt
        L  = self.wheelbase
        A = np.array([
            [1.0, dt*v, 0.0, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])
        B = np.array([
            [0.0, 0.0],
            [0.0, 0.0],
            [0.0, dt],
            [dt*(v/L), 0.0]
        ])
        return A, B

    def control_step(self):
        # Target speed from curvature & obstacle
        v_target_curv = max(self.v_min, self.v_max / (1.0 + self.kappa_speed_coeff * abs(self.curvature)))
        v_target_obs  = max(self.v_min, min(self.v_max, (self.obstacle_dist - self.obs_buffer)))
        v_ref = min(v_target_curv, v_target_obs, self.v_max)

        # Build MPC problem
        N  = self.N
        A, B = self.build_linearized_matrices(self.v_current)

        x = cp.Variable((4, N+1))
        u = cp.Variable((2, N))  # [delta, a]
        du = cp.Variable((2, N)) # input rate proxy

        # Initial state
        x0 = np.array([self.lateral_error, self.heading_error, self.v_current, self.yaw_rate])

        cost = 0
        constraints = []

        # Dynamics
        constraints += [x[:,0] == x0]
        for k in range(N):
            constraints += [x[:,k+1] == A @ x[:,k] + B @ u[:,k]]
            # Actuator bounds
            constraints += [cp.abs(u[0,k]) <= self.steer_lim]
            constraints += [u[1,k] <= self.a_max, u[1,k] >= -self.a_max]
            # Speed bounds
            constraints += [x[2,k] <= self.v_max, x[2,k] >= self.v_min]
            # Steering rate (approx via du)
            if k == 0:
                du_k = u[:,k] - self.u_prev
            else:
                du_k = u[:,k] - u[:,k-1]
            constraints += [cp.abs(du_k[0]) <= self.steer_rate_lim * self.dt]
            constraints += [cp.abs(du_k[1]) <= self.a_max * self.dt]
            cost += self.w_e_y   * cp.square(x[0,k])
            cost += self.w_e_psi * cp.square(x[1,k])
            cost += self.w_v_err * cp.square(x[2,k] - v_ref)
            cost += self.w_r     * cp.square(x[3,k])
            cost += self.w_du    * cp.sum_squares(du_k)

        # Terminal cost
        cost += self.w_e_y   * cp.square(x[0,N])
        cost += self.w_e_psi * cp.square(x[1,N])
        cost += self.w_v_err * cp.square(x[2,N] - v_ref)
        cost += self.w_r     * cp.square(x[3,N])

        prob = cp.Problem(cp.Minimize(cost), constraints)
        try:
            prob.solve(solver=cp.OSQP, warm_start=True, max_iter=6000, eps_abs=1e-3, eps_rel=1e-3)
        except Exception as e:
            self.get_logger().warn(f'MPC solve failed: {e}')
            return

        if u.value is None:
            self.get_logger().warn('MPC returned no solution.')
            return

        u0 = u.value[:,0]
        delta_cmd = float(np.clip(u0[0], -self.steer_lim, self.steer_lim))
        # Integrate acceleration to speed command as forward velocity
        v_cmd = float(np.clip(self.v_current + self.dt * u0[1], self.v_min, self.v_max))

        # Publish as Twist: linear.x = speed, angular.z = steering angle
        tw = Twist()
        tw.linear.x = v_cmd
        tw.angular.z = delta_cmd
        self.pub_cmd.publish(tw)

        # Store for rate constraint
        self.u_prev = u0

def main():
    rclpy.init()
    node = MPCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
