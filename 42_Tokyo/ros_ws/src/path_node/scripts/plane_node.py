#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray
from sensor_msgs_py import point_cloud2 as pc2

class PlaneEstimatorNode(Node):
    def __init__(self):
        super().__init__('plane_estimator_node')
        self.sub = self.create_subscription(PointCloud2, '/camera/point_cloud', self.cb, 10)
        self.pub_plane = self.create_publisher(Float32MultiArray, '/floor_plane', 10)   # [a,b,c,d] for ax+by+cz+d=0
        self.pub_floor_mask_pc = self.create_publisher(PointCloud2, '/floor_points', 10)
        # Parameters
        self.declare_parameter('ransac_distance_threshold', 0.02)   # meters
        self.declare_parameter('ransac_n', 3)
        self.declare_parameter('num_iterations', 3000)
        self.declare_parameter('up_axis', [0.0, 0.0, 1.0])
        self.declare_parameter('up_angle_max_deg', 20.0)

    def cb(self, msg: PointCloud2):
        try:
            pts = []
            for p in pc2.read_points(msg, skip_nans=True, field_names=('x','y','z')):
                pts.append([p[0], p[1], p[2]])
            if len(pts) < 1000:
                return
            pts_np = np.asarray(pts, dtype=np.float32)

            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts_np)
            dist_thr = self.get_parameter('ransac_distance_threshold').get_parameter_value().double_value
            ransac_n = self.get_parameter('ransac_n').get_parameter_value().integer_value
            num_iter = self.get_parameter('num_iterations').get_parameter_value().integer_value

            plane_model, inliers = pcd.segment_plane(distance_threshold=dist_thr,
                                                     ransac_n=ransac_n,
                                                     num_iterations=num_iter)
            a, b, c, d = plane_model  # ax+by+cz+d=0
            # Up constraint (ensure normal is near +Z)
            up = np.array(self.get_parameter('up_axis').get_parameter_value().double_array_value, dtype=np.float32)
            up_angle_max = np.deg2rad(self.get_parameter('up_angle_max_deg').get_parameter_value().double_value)
            n = np.array([a, b, c], dtype=np.float32)
            n_norm = n / (np.linalg.norm(n) + 1e-9)
            angle = np.arccos(np.clip(np.dot(n_norm, up) , -1.0, 1.0))
            if angle > up_angle_max:
                # If normal points downward, flip
                if angle > np.pi/2:
                    a, b, c, d = -a, -b, -c, -d

            # Publish plane coefficients
            coeff_msg = Float32MultiArray()
            coeff_msg.data = [float(a), float(b), float(c), float(d)]
            self.pub_plane.publish(coeff_msg)

            # Publish floor inliers as PointCloud2
            floor_np = pts_np[np.array(inliers)]
            floor_pc_msg = pc2.create_cloud_xyz32(msg.header, floor_np.tolist())
            self.pub_floor_mask_pc.publish(floor_pc_msg)

        except Exception as e:
            self.get_logger().warn(f'PlaneEstimator error: {e}')

def main():
    rclpy.init()
    node = PlaneEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
