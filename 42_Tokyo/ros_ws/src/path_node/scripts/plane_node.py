#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from sensor_msgs.msg import PointField

def fit_plane_from_three_points(p1, p2, p3):
    v1 = p2 - p1
    v2 = p3 - p1
    n = np.cross(v1, v2)
    norm = np.linalg.norm(n)
    if norm == 0.0:
        return None, None
    n = n / norm
    d = -np.dot(n, p1)
    return n, d

def ransac_plane(points, num_iter=300, dist_thresh=0.02, up_axis=np.array([0.0, 0.0, 1.0]), up_angle_max_deg=25.0):
    """
    points: (N,3) numpy array
    returns: (normal(3,), d), inlier_indices
    """
    N = points.shape[0]
    if N < 3:
        return None, None
    best_inliers = None
    best_plane = None
    best_count = 0
    cos_thresh = math.cos(math.radians(up_angle_max_deg))
    rng = np.random.default_rng()
    for _ in range(num_iter):
        # sample 3 distinct points
        idx = rng.choice(N, 3, replace=False)
        p1, p2, p3 = points[idx]
        n, d = fit_plane_from_three_points(p1, p2, p3)
        if n is None:
            continue
        # optional: constrain plane orientation near "up_axis"
        # We want plane normal roughly aligned with up_axis (i.e., floor normal ~ up).
        # Accept if dot(n, up_axis) >= cos_thresh
        if np.dot(n, up_axis) < cos_thresh:
            continue
        # distances to plane
        dist = np.abs(points @ n + d)
        inliers = np.where(dist < dist_thresh)[0]
        count = inliers.size
        if count > best_count:
            best_count = count
            best_inliers = inliers
            best_plane = (n, d)
    return best_plane, best_inliers


def create_pointcloud2(points_xyz, frame_id):
    """
    points_xyz: (M,3) float32 numpy array
    """
    header = rclpy.clock.Clock().now().to_msg()
    fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud_bytes = points_xyz.astype(np.float32).tobytes()
    pc2_msg = PointCloud2()
    pc2_msg.header.stamp = header
    pc2_msg.header.frame_id = frame_id
    pc2_msg.height = 1
    pc2_msg.width = points_xyz.shape[0]
    pc2_msg.fields = fields
    pc2_msg.is_bigendian = False
    pc2_msg.point_step = 12
    pc2_msg.row_step = pc2_msg.point_step * pc2_msg.width
    pc2_msg.is_dense = True
    pc2_msg.data = cloud_bytes
    return pc2_msg

class PlaneEstimatorNode(Node):
    def __init__(self):
        super().__init__('plane_estimator_node')
        # Parameters
        self.declare_parameter('input_cloud_topic', '/point_cloud')
        self.declare_parameter('ransac_distance_threshold', 0.02)  # meters
        self.declare_parameter('num_iterations', 300)
        self.declare_parameter('up_axis', [0.0, 0.0, 1.0])
        self.declare_parameter('up_angle_max_deg', 25.0)
        self.declare_parameter('voxel_size', 0.03)  # downsample before RANSAC
        self.declare_parameter('max_points', 5000)  # clamp for Pi performance
        # State
        self.frame_id = 'base_link'
        # I/O
        input_topic = self.get_parameter('input_cloud_topic').get_parameter_value().string_value
        self.sub_cloud = self.create_subscription(PointCloud2, input_topic, self.on_cloud, 10)
        self.pub_floor_points = self.create_publisher(PointCloud2, '/floor_points', 10)
        self.pub_floor_plane = self.create_publisher(Float32MultiArray, '/floor_plane', 10)
        self.get_logger().info(f'PlaneEstimatorNode subscribed to {input_topic}')

    def on_cloud(self, msg: PointCloud2):
        # Extract XYZ from PointCloud2
        try:
            gen = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            pts = np.array([ [x, y, z] for x, y, z in gen ], dtype=np.float32)
        except Exception as e:
            self.get_logger().warn(f'Failed to parse PointCloud2: {e}')
            return
        if pts.size == 0:
            self.get_logger().warn('Empty point cloud.')
            return
        self.frame_id = msg.header.frame_id if msg.header.frame_id else self.frame_id
        # Downsample / clamp for performance
        voxel_size = float(self.get_parameter('voxel_size').value)
        max_points = int(self.get_parameter('max_points').value)
        pts_ds = self.voxel_downsample(pts, voxel_size)
        if pts_ds.shape[0] > max_points:
            idx = np.random.choice(pts_ds.shape[0], max_points, replace=False)
            pts_ds = pts_ds[idx]
        # Run RANSAC
        dist_thresh = float(self.get_parameter('ransac_distance_threshold').value)
        num_iter = int(self.get_parameter('num_iterations').value)
        up_axis = np.array(self.get_parameter('up_axis').value, dtype=np.float32)
        up_angle_max_deg = float(self.get_parameter('up_angle_max_deg').value)
        plane, inliers_idx = ransac_plane(
            pts_ds, num_iter=num_iter, dist_thresh=dist_thresh,
            up_axis=up_axis, up_angle_max_deg=up_angle_max_deg
        )
        if plane is None or inliers_idx is None or inliers_idx.size == 0:
            self.get_logger().warn('RANSAC failed to find floor plane.')
            return
        n, d = plane
        inliers = pts_ds[inliers_idx]
        # Publish floor_points
        floor_cloud = create_pointcloud2(inliers, self.frame_id)
        self.pub_floor_points.publish(floor_cloud)
        # Publish floor_plane coefficients [a, b, c, d]
        coeff = Float32MultiArray()
        coeff.data = [float(n[0]), float(n[1]), float(n[2]), float(d)]
        self.pub_floor_plane.publish(coeff)
        # Debug log
        self.get_logger().info(f'Floor inliers: {inliers.shape[0]} | normal={n.tolist()} d={float(d):.4f}')

    def voxel_downsample(self, points_xyz, voxel_size):
        if voxel_size <= 0.0:
            return points_xyz
        # Hash-based voxel grid downsampling
        vox_idx = np.floor(points_xyz / voxel_size).astype(np.int32)
        # Create unique keys
        keys = vox_idx[:, 0].astype(np.int64) << 42
        keys |= vox_idx[:, 1].astype(np.int64) << 21
        keys |= vox_idx[:, 2].astype(np.int64)
        # Pick one point per voxel (first occurrence)
        _, unique_indices = np.unique(keys, return_index=True)
        return points_xyz[unique_indices]

def main():
    rclpy.init()
    node = PlaneEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
