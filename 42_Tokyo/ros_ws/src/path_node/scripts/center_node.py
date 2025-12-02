#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseArray

class CenterlinePlannerNode(Node):
    def __init__(self):
        super().__init__('centerline_planner_node')
        self.bridge = CvBridge()

        # Subscribers / Publishers
        self.sub = self.create_subscription(Image, '/lane_mask', self.cb, 10)
        self.pub_path = self.create_publisher(Path, '/planned_path', 10)
        self.pub_waypoints = self.create_publisher(PoseArray, '/waypoints', 10)

        # Parameters
        self.declare_parameter('grid_resolution', 0.05)   # m/px
        self.declare_parameter('arc_resample_m', 0.2)     # resample step in meters
        self.declare_parameter('skeleton_window', 7)      # smoothing window

    def cb(self, msg: Image):
        lane = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        if lane is None or lane.size == 0:
            return

        # Skeletonization (簡易的にモルフォロジーで細線化)
        skel = self.morph_skeleton(lane)

        H, W = skel.shape
        cx, cy = W // 2, H // 2
        ys, xs = np.where(skel > 0)
        if len(xs) < 10:
            return

        # Forward filter: keep points ahead of robot center
        mask_forward = ys < cy
        xs_f = xs[mask_forward]
        ys_f = ys[mask_forward]
        if len(xs_f) < 10:
            xs_f, ys_f = xs, ys  # fallback

        # Order points by increasing y (forward direction)
        idx = np.argsort(ys_f)
        pts_px = np.column_stack([xs_f[idx], ys_f[idx]]).astype(np.float32)

        # Smooth by moving average
        window = self.get_parameter('skeleton_window').get_parameter_value().integer_value
        if len(pts_px) >= window:
            kernel = np.ones((window, 1), dtype=np.float32) / window
            xs_s = cv2.filter2D(pts_px[:,0], -1, kernel.squeeze(), borderType=cv2.BORDER_REPLICATE)
            ys_s = cv2.filter2D(pts_px[:,1], -1, kernel.squeeze(), borderType=cv2.BORDER_REPLICATE)
            pts_px = np.column_stack([xs_s, ys_s])

        # Convert to meters (base_link frame)
        res = self.get_parameter('grid_resolution').get_parameter_value().double_value
        step_m = self.get_parameter('arc_resample_m').get_parameter_value().double_value
        pts_m = (pts_px - np.array([cx, cy])) * res
        pts_m[:,1] = -pts_m[:,1]  # y forward

        # Resample by arc length
        path_pts = self.arc_resample(pts_m, step_m)
        if len(path_pts) == 0:
            return

        # Publish Path
        path = Path()
        path.header = msg.header
        path.header.frame_id = 'base_link'
        for x, y in path_pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)

        # Publish Waypoints (PoseArray)
        waypoints = PoseArray()
        waypoints.header = path.header
        for ps in path.poses:
            waypoints.poses.append(ps.pose)
        self.pub_waypoints.publish(waypoints)

    def morph_skeleton(self, img_bin):
        _, bin_img = cv2.threshold(img_bin, 127, 255, cv2.THRESH_BINARY)
        skel = np.zeros_like(bin_img)
        element = cv2.getStructuringElement(cv2.MORPH_CROSS, (3,3))
        eroded = bin_img.copy()
        while True:
            opened = cv2.morphologyEx(eroded, cv2.MORPH_OPEN, element)
            temp = cv2.subtract(eroded, opened)
            skel = cv2.bitwise_or(skel, temp)
            eroded = cv2.erode(eroded, element)
            if cv2.countNonZero(eroded) == 0:
                break
        return skel

    def arc_resample(self, pts, step):
        if len(pts) < 2:
            return []
        dists = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        s = np.insert(np.cumsum(dists), 0, 0.0)
        total = s[-1]
        if total < step:
            return pts.tolist()
        target_s = np.arange(0.0, total, step)
        resampled = []
        for ts in target_s:
            i = np.searchsorted(s, ts) - 1
            i = max(0, min(i, len(pts)-2))
            t = (ts - s[i]) / max(dists[i], 1e-6)
            p = pts[i] * (1 - t) + pts[i+1] * t
            resampled.append(p)
        return [tuple(p.tolist()) for p in resampled]

def main():
    rclpy.init()
    node = CenterlinePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
