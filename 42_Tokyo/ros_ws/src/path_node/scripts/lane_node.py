#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import numpy as np
import cv2

# ---------- Helper geometry/fit utilities ----------
def select_ground_roi(depth, roi_ratio=0.4, pitch_rad=0.0):
    """
    Ground-focused ROI: bottom band of the image. Adjust height by pitch.
    depth: HxW float32 depth [m]
    roi_ratio: fraction of image height for ROI
    pitch_rad: IMU pitch for adaptive vertical offset
    """
    H, W = depth.shape
    base_h = int(H * roi_ratio)
    # pitchによる微調整（前傾でROIをやや上へ）
    offset = int((pitch_rad / (np.deg2rad(10) + 1e-6)) * (H * 0.05))
    y0 = max(0, H - base_h - offset)
    roi = depth[y0:H, :]
    return roi, y0

def depth_to_points(roi_depth, fx, fy, cx, cy, y0):
    """
    Convert ROI depth image to camera coordinates point cloud.
    Assume pinhole model and depth in meters. Z forward, X right, Y down (camera frame).
    """
    h, w = roi_depth.shape
    ys, xs = np.mgrid[y0:y0+h, 0:w]
    z = roi_depth.reshape(-1) / 1000.0
    valid = np.isfinite(z) & (z > 0.05) & (z < 10.0)
    xs = xs.reshape(-1)[valid]
    ys = ys.reshape(-1)[valid]
    z = z[valid]
    X = (xs - cx) * z / fx
    Y = (ys - cy) * z / fy
    Z = z
    P = np.stack([X, Y, Z], axis=1)  # Nx3
    return P

def ransac_plane_fit(P, max_iter=300, tol=0.02, min_inliers=500):
    """
    Fit plane n·x + d = 0 via RANSAC. Return (n, d) with ||n||=1.
    """
    if P.shape[0] < 100:
        return None
    rng = np.random.default_rng()
    best_inliers = None
    best_model = None
    N = P.shape[0]
    for _ in range(max_iter):
        idx = rng.choice(N, size=3, replace=False)
        A, B, C = P[idx]
        n = np.cross(B - A, C - A)
        norm = np.linalg.norm(n)
        if norm < 1e-6:
            continue
        n = n / norm
        d = -np.dot(n, A)
        dist = np.abs(P @ n + d)
        inliers = dist < tol
        if best_inliers is None or inliers.sum() > best_inliers.sum():
            best_inliers = inliers
            best_model = (n, d)
    if best_inliers is None or best_inliers.sum() < min_inliers:
        return None
    # refine on inliers with least squares
    Q = P[best_inliers]
    # PCA-based normal
    Qc = Q - Q.mean(axis=0)
    _, _, Vt = np.linalg.svd(Qc, full_matrices=False)
    n = Vt[-1]
    n = n / (np.linalg.norm(n) + 1e-9)
    d = -np.dot(n, Q.mean(axis=0))
    return (n, d)

def build_ipm_homography(n, d, K, ground_z_forward=True):
    """
    Approximate IPM: map image pixels to ground plane coordinates using homography.
    We treat ground plane with normal n and offset d in camera frame.
    K: camera matrix
    """
    # For practical purposes on sparse ToF, construct a pseudo-homography by
    # projecting rays to the plane: x_img -> ray -> intersection -> ground coords.
    # We'll implement a function instead of a fixed H.
    return {"n": n, "d": d, "K": K}

def project_image_to_plane(depth, y0, ipm, sample_step=2):
    """
    Generate a top-down (IPM) occupancy-like image by projecting ROI pixels to plane grid.
    """
    K = ipm["K"]
    fx, fy, cx, cy = K[0,0], K[1,1], K[0,2], K[1,2]
    h, w = depth.shape
    grid_scale = 0.05  # 5 cm per cell
    max_forward = 5.0  # 5 m
    lateral_span = 3.0 # +/-3 m
    Wg = int(lateral_span * 2 / grid_scale)
    Hg = int(max_forward / grid_scale)
    ipm_img = np.zeros((Hg, Wg), dtype=np.uint8)

    ys, xs = np.mgrid[y0:y0+h:sample_step, 0:w:sample_step]
    z = depth[::sample_step, ::sample_step].reshape(-1)
    valid = np.isfinite(z) & (z > 0.05) & (z < max_forward)
    xs = xs.reshape(-1)[valid]
    ys = ys.reshape(-1)[valid]
    z = z[valid]
    X = (xs - cx) * z / fx
    Y = (ys - cy) * z / fy
    Z = z
    # We consider ground plane intersection; for sparse ToF, approximate using Z as forward.
    # Here we simply place points by (forward=Z, lateral=X) ignoring height for occupancy.
    forward = Z
    lateral = X
    gi = np.clip((forward / grid_scale).astype(int), 0, Hg - 1)
    gj = np.clip(((lateral + lateral_span) / grid_scale).astype(int), 0, Wg - 1)
    ipm_img[gi, gj] = 255
    return ipm_img, grid_scale

def extract_lane_boundaries(ipm_img):
    """
    Emphasize longitudinal structures, threshold, and detect left/right boundaries.
    """
    # Blur + Sobel in lateral direction to highlight vertical lines (forward axis)
    blur = cv2.GaussianBlur(ipm_img, (5,5), 0)
    sobelx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
    mag = np.abs(sobelx)
    mag = (mag / (mag.max() + 1e-6) * 255).astype(np.uint8)
    # Adaptive threshold
    th = cv2.adaptiveThreshold(mag, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                               cv2.THRESH_BINARY, 15, -5)
    # Morphological closing to connect sparse responses
    kernel = np.ones((7,3), np.uint8)
    binimg = cv2.morphologyEx(th, cv2.MORPH_CLOSE, kernel, iterations=2)
    # Hough lines
    lines = cv2.HoughLinesP(binimg, 1, np.pi/180, threshold=40, minLineLength=20, maxLineGap=15)
    if lines is None:
        return None, None, binimg
    # Cluster by lateral position: left/right groups
    centers = []
    for l in lines[:,0]:
        x1,y1,x2,y2 = l
        centers.append(( (x1+x2)/2.0, (y1+y2)/2.0 ))
    centers = np.array(centers)
    if centers.shape[0] < 4:
        return None, None, binimg
    # k-means into 2 clusters (left/right)
    Z = centers[:,0].reshape(-1,1).astype(np.float32)
    criteria = (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER, 20, 0.5)
    ret, labels, cxy = cv2.kmeans(Z, 2, None, criteria, 10, cv2.KMEANS_PP_CENTERS)
    left_group = centers[labels.flatten()==(0 if cxy[0,0]<cxy[1,0] else 1)]
    right_group = centers[labels.flatten()==(1 if cxy[0,0]<cxy[1,0] else 0)]
    # Fit polyline along forward axis by linear regression y vs x per group (or spline)
    # We'll compute average lateral positions per forward slice
    
    def group_poly(group):
        if group.shape[0] < 3:
            return None
        # simple linear fit x = a*y + b (y is forward pixel index)
        y = group[:,1]
        x = group[:,0]
        A = np.vstack([y, np.ones_like(y)]).T
        a,b = np.linalg.lstsq(A, x, rcond=None)[0]
        return a,b
    left_fit = group_poly(left_group)
    right_fit = group_poly(right_group)
    return left_fit, right_fit, binimg

def estimate_centerline_and_curvature(left_fit, right_fit, img_h):
    """
    Compute centerline heading and curvature from left/right linear fits.
    For simplicity: centerline is midpoint of x at given y; curvature ~ d(theta)/ds approximated by small slope difference.
    """
    if left_fit is None or right_fit is None:
        return None, None
    aL,bL = left_fit
    aR,bR = right_fit
    # slope in x vs y -> heading angle relative to forward axis
    thetaL = np.arctan2(aL, 1.0)
    thetaR = np.arctan2(aR, 1.0)
    theta_center = 0.5*(thetaL+thetaR)
    # curvature proxy: difference in slope normalized by lane width across image height
    y_mid = img_h*0.5
    xL = aL*y_mid + bL
    xR = aR*y_mid + bR
    lane_width_px = max(5.0, np.abs(xR - xL))
    curvature = np.abs(thetaR - thetaL) / (lane_width_px + 1e-6)
    return theta_center, curvature

def compute_lateral_error(ipm_img, grid_scale):
    """
    Lateral error: difference between vehicle center (middle column) and lane center at near-forward band.
    """
    H, W = ipm_img.shape
    near_band = ipm_img[int(H*0.2):int(H*0.4), :]
    col_sum = near_band.sum(axis=0)
    if col_sum.sum() < 1e-3:
        return None
    center_col = np.argmax(col_sum)
    vehicle_center_col = W//2
    lateral_err_cols = (center_col - vehicle_center_col)
    lateral_err_m = lateral_err_cols * grid_scale
    return lateral_err_m

def estimate_obstacle_distance(ipm_img, grid_scale):
    """
    Scan along central band for nearest occupied cell ahead.
    """
    H, W = ipm_img.shape
    j_center = W//2
    band = ipm_img[:, max(0,j_center-3):min(W,j_center+4)]
    idx = np.where(band.any(axis=1))[0]
    if idx.size == 0:
        return np.inf
    forward_cells = idx.min()
    return forward_cells * grid_scale

# ---------- ROS2 Node ----------
class LaneEstimatorNode(Node):
    def __init__(self):
        super().__init__('lane_estimator_node')
        self.bridge = CvBridge()
        # Camera intrinsics (parametrize as needed)
        self.fx = self.declare_parameter('fx', 300.0).get_parameter_value().double_value
        self.fy = self.declare_parameter('fy', 300.0).get_parameter_value().double_value
        self.cx = self.declare_parameter('cx', 160.0).get_parameter_value().double_value
        self.cy = self.declare_parameter('cy', 120.0).get_parameter_value().double_value
        self.roi_ratio = self.declare_parameter('roi_ratio', 0.5).get_parameter_value().double_value
        self.pitch_rad = 0.0
        self.heading_rad = 0.0
        self.speed_mps = 0.0
        self.yaw_rate = 0.0
        self.sub_depth = self.create_subscription(Image, '/depth_image', self.on_depth, 10)
        self.sub_odom  = self.create_subscription(Odometry, '/fuse_odom', self.on_odom, 20)
        self.pub_lane  = self.create_publisher(Float32MultiArray, '/lane_state', 10)
        self.get_logger().info('LaneEstimatorNode started.')

    def on_odom(self, msg: Odometry):
        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        # yaw (Z) extraction
        ysqr = q.y * q.y
        t3 = +2.0 * (q.w * q.z + q.x * q.y)
        t4 = +1.0 - 2.0 * (ysqr + q.z * q.z)
        self.heading_rad = np.arctan2(t3, t4)
        self.speed_mps = msg.twist.twist.linear.x
        self.yaw_rate = msg.twist.twist.angular.z
        # Pitch from orientation if available (optional)
        t0 = +2.0 * (q.w * q.x + q.y * q.z)
        t1 = +1.0 - 2.0 * (q.x * q.x + ysqr)
        roll = np.arctan2(t0, t1)
        t2 = +2.0 * (q.w * q.y - q.z * q.x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch = np.arcsin(t2)
        self.pitch_rad = pitch

    def on_depth(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        except Exception as e:
            self.get_logger().warn(f'Failed to convert depth image: {e}')
            return
        if depth is None:
            return
        # 2.1 ROI selection
        roi, y0 = select_ground_roi(depth, roi_ratio=self.roi_ratio, pitch_rad=self.pitch_rad)
        # 2.2 Road plane estimation via RANSAC
        K = np.array([[self.fx, 0, self.cx],
                      [0, self.fy, self.cy],
                      [0, 0, 1]], dtype=np.float32)
        P = depth_to_points(roi, self.fx, self.fy, self.cx, self.cy, y0)
        plane = ransac_plane_fit(P, max_iter=200, tol=0.03, min_inliers=300)
        if plane is None:
            self.get_logger().warn('Plane estimation failed; skipping frame.')
            return
        n, d = plane
        # Bird's-eye IPM projection
        ipm = build_ipm_homography(n, d, K)
        ipm_img, grid_scale = project_image_to_plane(roi, y0, ipm, sample_step=2)
        # 2.3 Lane boundary extraction
        left_fit, right_fit, _vis = extract_lane_boundaries(ipm_img)
        # Centerline heading & curvature
        theta_center, curvature = estimate_centerline_and_curvature(left_fit, right_fit, ipm_img.shape[0])
        if theta_center is None:
            # fallback: heading error from yaw only
            heading_error = 0.0
            curvature = 0.0
        else:
            # heading error = vehicle yaw - centerline heading
            heading_error = self.heading_rad - theta_center
        # 2.4 Lateral error & obstacle distance
        lateral_error = compute_lateral_error(ipm_img, grid_scale)
        if lateral_error is None:
            lateral_error = 0.0
        obstacle_dist = estimate_obstacle_distance(ipm_img, grid_scale)
        # Publish lane_state = [lateral_error, heading_error, curvature, obstacle_distance]
        arr = Float32MultiArray()
        arr.data = [float(lateral_error), float(heading_error), float(curvature), float(obstacle_dist)]
        self.pub_lane.publish(arr)

def main():
    rclpy.init()
    node = LaneEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
