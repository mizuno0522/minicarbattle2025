#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseArray

class CenterlinePlannerNode(Node):
    def __init__(self):
        super().__init__('centerline_planner_node')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/lane_mask', self.cb, 10)
        self.pub_path = self.create_publisher(Path, '/planned_path', 10)
        self.pub_waypoints = self.create_publisher(PoseArray, '/waypoints', 10)
        # Parameters
        self.declare_parameter('skeleton_prune_minlen_px', 10)
        self.declare_parameter('arc_resample_m', 0.2)
        self.declare_parameter('grid_resolution', 0.05)
        self.declare_parameter('forward_select_angle_deg', 60.0)

    def cb(self, msg: Image):
        lane = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        if lane is None or lane.size == 0:
            return
        # Skeletonization (Zhang-Suen or OpenCV ximgproc alternative; here thin by morphology)
        skel = self.morph_skeleton(lane)
        # Choose forward branch: prioritize pixels ahead of robot center
        H, W = skel.shape
        cx, cy = W//2, H//2
        ys, xs = np.where(skel > 0)
        if len(xs) < 10:
            return
        # Simple forward filter: keep points with y < cy (ahead)
        mask_forward = ys < cy
        xs_f = xs[mask_forward]
        ys_f = ys[mask_forward]
        if len(xs_f) < 10:
            xs_f, ys_f = xs, ys  # fallback
        # Order points by increasing y (forward) then smooth and resample
        idx = np.argsort(ys_f)
        pts_px = np.column_stack([xs_f[idx], ys_f[idx]]).astype(np.float32)
        # Fit and smooth by moving average
        window = 7
        if len(pts_px) >= window:
            kernel = np.ones((window, 1), dtype=np.float32) / window
            xs_s = cv2.filter2D(pts_px[:,0], -1, kernel.squeeze(), borderType=cv2.BORDER_REPLICATE)
            ys_s = cv2.filter2D(pts_px[:,1], -1, kernel.squeeze(), borderType=cv2.BORDER_REPLICATE)
            pts_px = np.column_stack([xs_s, ys_s])
        # Resample by arc length in meters
        res = self.get_parameter('grid_resolution').get_parameter_value().double_value
        step_m = self.get_parameter('arc_resample_m').get_parameter_value().double_value
        pts_m = (pts_px - np.array([cx, cy])) * res  # robot at (0,0), x right, y down -> map y needs sign flip
        pts_m[:,1] = -pts_m[:,1]  # y forward
        path_pts = self.arc_resample(pts_m, step_m)
        if len(path_pts) == 0:
            return
        # Publish Path in base_link frame
        path = Path()
        path.header = msg.header
        path.header.frame_id = 'base_link'
        waypoints = PoseArray()
        waypoints.header = path.header
        for x, y in path_pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
            # also add to PoseArray
            wp = ps.pose
            waypoints.poses.append(wp)
        self.pub_path.publish(path)
        self.pub_waypoints.publish(waypoints)

    def morph_skeleton(self, img_bin):
        # Ensure binary
        _, bin_img = cv2.threshold(img_bin, 127, 255, cv2.THRESH_BINARY)
        # Thinning via morphological iteration
        skel = np.zeros_like(bin_img)
        element = cv2.getStructuringElement(cv2.MORPH_CROSS, (3,3))
        done = False
        temp = None
        eroded = bin_img.copy()
        while not done:
            opened = cv2.morphologyEx(eroded, cv2.MORPH_OPEN, element)
            temp = cv2.subtract(eroded, opened)
            skel = cv2.bitwise_or(skel, temp)
            eroded = cv2.erode(eroded, element)
            done = (cv2.countNonZero(eroded) == 0)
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
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
