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

        # Parameters (tunable)
        self.declare_parameter('grid_resolution', 0.05)      # m/px
        self.declare_parameter('arc_resample_m', 0.2)        # path resample step [m]
        self.declare_parameter('smooth_window', 7)           # moving average window (odd >=3)
        self.declare_parameter('roi_top_ratio', 0.15)        # 0..1 (crop top)
        self.declare_parameter('roi_bottom_ratio', 0.95)     # 0..1 (crop bottom)
        self.declare_parameter('min_row_pixels', 8)          # min white pixels per row to accept
        self.declare_parameter('min_total_pixels', 200)      # min global white pixels to proceed
        self.declare_parameter('flip_x', False)              # invert left/right if needed
        self.declare_parameter('median_ksize', 3)            # median blur kernel (odd, 0/1=disable)

        self.get_logger().info('CenterlinePlannerNode started.')

    def cb(self, msg: Image):
        # Receive lane mask (mono8 expected)
        lane = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        if lane is None or lane.size == 0:
            self.get_logger().warn('lane.size == 0')
            return

        # Optional denoise
        k = self.get_parameter('median_ksize').get_parameter_value().integer_value
        if k >= 3 and k % 2 == 1:
            lane = cv2.medianBlur(lane, k)

        H, W = lane.shape
        total_white = int(np.count_nonzero(lane))
        min_total = self.get_parameter('min_total_pixels').get_parameter_value().integer_value
        if total_white < min_total:
            self.get_logger().info(f'too few white pixels: {total_white} < {min_total}')
            return

        # ROI selection by vertical ratios (image origin: top-left)
        top_r = self.get_parameter('roi_top_ratio').get_parameter_value().double_value
        bot_r = self.get_parameter('roi_bottom_ratio').get_parameter_value().double_value
        y0 = max(0, min(H-1, int(H * top_r)))
        y1 = max(0, min(H,   int(H * bot_r)))
        roi = lane[y0:y1, :]
        RH, RW = roi.shape
        cy_img = y0 + RH // 2
        cx_img = RW // 2

        # Row-wise center extraction: for each row, take min/max x of white pixels and compute midpoint
        min_row = self.get_parameter('min_row_pixels').get_parameter_value().integer_value
        centers = []
        for dy in range(RH):
            y = y0 + dy
            xs_row = np.where(roi[dy, :] > 0)[0]
            if xs_row.size >= min_row:
                x_center = (float(xs_row.min()) + float(xs_row.max())) * 0.5
                centers.append([x_center, float(y)])

        if len(centers) < 10:
            self.get_logger().info(f'too few center points: {len(centers)}')
            return

        pts_px = np.array(centers, dtype=np.float32)

        # Keep forward points (image y smaller than robot center y -> ahead depends on camera mount)
        # Here we define forward as smaller y than image center (upwards). If your forward is downward, invert condition.
        mask_forward = pts_px[:, 1] < cy_img
        if np.count_nonzero(mask_forward) >= 10:
            pts_px = pts_px[mask_forward]
        else:
            self.get_logger().info('forward filter fallback (using all points)')

        # Sort by increasing y (forward direction)
        idx = np.argsort(pts_px[:, 1])
        pts_px = pts_px[idx]

        # Smooth (moving average)
        win = self.get_parameter('smooth_window').get_parameter_value().integer_value
        if win >= 3 and win % 2 == 1 and len(pts_px) >= win:
            kernel = np.ones((win,), dtype=np.float32) / float(win)
            xs_s = cv2.filter2D(pts_px[:, 0], -1, kernel, borderType=cv2.BORDER_REPLICATE)
            ys_s = cv2.filter2D(pts_px[:, 1], -1, kernel, borderType=cv2.BORDER_REPLICATE)
            pts_px = np.column_stack([xs_s, ys_s]).astype(np.float32)

        # Pixel -> meters (base_link frame)
        res = self.get_parameter('grid_resolution').get_parameter_value().double_value
        flip_x = self.get_parameter('flip_x').get_parameter_value().bool_value

        # Translate so that image center is (0,0), scale by resolution
        pts_m = (pts_px - np.array([cx_img, cy_img], dtype=np.float32)) * float(res)

        # Define axes:
        # x: left(+)/right(-) or right(+)/left(-) depending on flip_x
        # y: forward (+)
        if flip_x:
            pts_m[:, 0] = -pts_m[:, 0]

        # Image y grows downward; define forward as +y by inverting sign
        pts_m[:, 1] = -pts_m[:, 1]

        # Resample
        step_m = self.get_parameter('arc_resample_m').get_parameter_value().double_value
        path_pts = self.arc_resample(pts_m, step_m)
        if len(path_pts) == 0:
            self.get_logger().info('len(path_pts) == 0')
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

        # Publish Waypoints
        waypoints = PoseArray()
        waypoints.header = path.header
        for ps in path.poses:
            waypoints.poses.append(ps.pose)
        self.pub_waypoints.publish(waypoints)

        # self.get_logger().info(f'published path={len(path.poses)} waypoints, white={total_white}, centers={len(centers)}')

    def arc_resample(self, pts: np.ndarray, step: float):
        if len(pts) < 2:
            return []
        dists = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        s = np.insert(np.cumsum(dists), 0, 0.0)
        total = float(s[-1])
        if total < step:
            return [tuple(p.tolist()) for p in pts]
        target_s = np.arange(0.0, total, step)
        resampled = []
        for ts in target_s:
            i = int(np.searchsorted(s, ts)) - 1
            i = max(0, min(i, len(pts) - 2))
            seg = float(max(dists[i], 1e-6))
            t = (ts - s[i]) / seg
            p = pts[i] * (1.0 - t) + pts[i + 1] * t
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
