#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, PointCloud2
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2 as pc2

class FusionLaneNode(Node):
    def __init__(self):
        super().__init__('fusion_lane_node')
        self.bridge = CvBridge()
        self.sub_edge = self.create_subscription(Image, '/edge_mask', self.cb_edge, 10)
        self.sub_floor = self.create_subscription(PointCloud2, '/floor_points', self.cb_floor, 10)
        self.pub_lane = self.create_publisher(Image, '/lane_mask', 10)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/lane_grid', 10)
        # Cache
        self.latest_edge = None
        self.latest_edge_header = None
        self.latest_floor = None
        # Parameters
        self.declare_parameter('grid_resolution', 0.05)   # m/cell
        self.declare_parameter('grid_width', 200)         # cells
        self.declare_parameter('grid_height', 200)        # cells
        self.declare_parameter('robot_radius', 0.25)      # m
        self.declare_parameter('safety_margin', 0.10)     # m
        self.declare_parameter('dilate_kernel', 5)
        self.declare_parameter('erode_kernel', 3)

    def cb_edge(self, msg: Image):
        self.latest_edge = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.latest_edge_header = msg.header
        self.try_fuse()

    def cb_floor(self, msg: PointCloud2):
        pts = np.array([[x, y, z] for x, y, z in pc2.read_points(msg, field_names=('x','y','z'), skip_nans=True)], dtype=np.float32)
        self.latest_floor = (pts, msg.header)
        self.try_fuse()

    def try_fuse(self):
        if self.latest_edge is None or self.latest_floor is None:
            return
        edge = self.latest_edge
        floor_pts, header = self.latest_floor

        # Build local occupancy grid around robot (assume floor points indicate free)
        res = self.get_parameter('grid_resolution').get_parameter_value().double_value
        W = self.get_parameter('grid_width').get_parameter_value().integer_value
        H = self.get_parameter('grid_height').get_parameter_value().integer_value
        # Center the robot in the grid
        origin_xy = np.array([-W/2*res, -H/2*res], dtype=np.float32)

        # Initialize grid
        occ = np.ones((H, W), dtype=np.uint8) * 127  # unknown
        # Mark floor points as free
        for x, y, z in floor_pts:
            gx = int((x - origin_xy[0]) / res)
            gy = int((y - origin_xy[1]) / res)
            if 0 <= gx < W and 0 <= gy < H:
                occ[gy, gx] = 0  # free

        # Edge mask -> occupied rim
        edge_resized = cv2.resize(edge, (W, H), interpolation=cv2.INTER_NEAREST)
        occ[edge_resized > 0] = 255  # occupied

        # Morphological safety inflation
        inflate_m = self.get_parameter('robot_radius').get_parameter_value().double_value + \
                    self.get_parameter('safety_margin').get_parameter_value().double_value
        inflate_px = max(1, int(inflate_m / res))
        dilate_k = self.get_parameter('dilate_kernel').get_parameter_value().integer_value
        erode_k = self.get_parameter('erode_kernel').get_parameter_value().integer_value
        kernel_d = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (max(dilate_k, inflate_px), max(dilate_k, inflate_px)))
        kernel_e = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (erode_k, erode_k))

        occ_bin = (occ == 255).astype(np.uint8) * 255
        occ_dil = cv2.dilate(occ_bin, kernel_d)
        free = (occ == 0).astype(np.uint8) * 255
        free_er = cv2.erode(free, kernel_e)

        lane = cv2.bitwise_and(free_er, cv2.bitwise_not(occ_dil))

        # Publish lane mask image
        corr_img = self.bridge.cv2_to_imgmsg(lane, encoding='mono8')
        corr_img.header = self.latest_edge_header if self.latest_edge_header else Header()
        self.pub_lane.publish(corr_img)

        # Publish OccupancyGrid (0 free, 100 occupied, -1 unknown)
        grid = OccupancyGrid()
        grid.header = header
        grid.info.resolution = res
        grid.info.width = W
        grid.info.height = H
        grid.info.origin.position.x = -W/2*res
        grid.info.origin.position.y = -H/2*res
        grid.info.origin.orientation.w = 1.0
        data = np.full((H, W), -1, dtype=np.int8)
        data[free_er > 0] = 0
        data[occ_dil > 0] = 100
        grid.data = data.flatten().tolist()
        self.pub_grid.publish(grid)

def main():
    rclpy.init()
    node = FusionLaneNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
