#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import cv2
import numpy as np
from cv_bridge import CvBridge

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
import rclpy.serialization

from sensor_msgs.msg import Image, Range, Imu
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry


# ==========================
# 設定
# ==========================

BAG_DIRS = [
    "rosbag2_2026_01_12-16_10_00",
    "rosbag2_2026_01_12-15_57_56",
    "rosbag2_2026_01_12-15_49_56",
    "rosbag2_2026_01_12-15_45_13",
    "rosbag2_2026_01_12-15_38_00",
]

OUT_PATH = "models/dataset.npz"

TOPIC_IMG = "/depth_image"

SONAR_TOPICS = [
    "/sonar/front_center",
    "/sonar/front_left",
    "/sonar/front_right",
    "/sonar/side_left",
    "/sonar/side_right",
]

TOPIC_IMU_RAW = "/imu/data_raw"
TOPIC_IMU_ORI = "/imu/orientation"

TOPIC_ODOM = "/odom"
TOPIC_CMD = "/cmd_vel"


# ==========================
# ユーティリティ
# ==========================

def preprocess_img(img):
    img = cv2.resize(img, (32, 32))
    img = img.astype(np.float32) / 255.0
    return img[None, :, :]


def is_valid(speed, sonar):
    if speed <= 0.01:
        return False
    if min(sonar) < 0.05:
        return False
    return True


def open_mcap_reader(folder):
    mcap_files = [f for f in os.listdir(folder) if f.endswith(".mcap")]
    if len(mcap_files) == 0:
        raise RuntimeError(f"No MCAP file found in {folder}")
    mcap_path = os.path.join(folder, mcap_files[0])

    storage = StorageOptions(uri=mcap_path, storage_id="mcap")
    converter = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader = SequentialReader()
    reader.open(storage, converter)
    return reader


# ==========================
# メイン処理
# ==========================

def main():
    bridge = CvBridge()

    imgs = []
    sonars = []
    imus = []
    speeds = []
    acts = []

    for folder in BAG_DIRS:
        print(f"Loading MCAP folder: {folder}")
        reader = open_mcap_reader(folder)

        buf_img = None
        buf_sonar = {topic: None for topic in SONAR_TOPICS}
        buf_imu_raw = None
        buf_imu_ori = None
        buf_speed = None
        buf_act = None

        while reader.has_next():
            topic, data, t = reader.read_next()

            if topic == TOPIC_IMG:
                msg = rclpy.serialization.deserialize_message(data, Image)
                img16 = bridge.imgmsg_to_cv2(msg, "mono16")
                img8 = (img16 / 256).astype(np.uint8)
                buf_img = img8

            elif topic in SONAR_TOPICS:
                msg = rclpy.serialization.deserialize_message(data, Range)
                buf_sonar[topic] = float(msg.range)

            elif topic == TOPIC_IMU_RAW:
                msg = rclpy.serialization.deserialize_message(data, Imu)
                gyro = [
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                ]
                accel = [
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z,
                ]
                buf_imu_raw = np.array(gyro + accel, dtype=np.float32)

            elif topic == TOPIC_IMU_ORI:
                msg = rclpy.serialization.deserialize_message(data, Quaternion)
                buf_imu_ori = np.array(
                    [msg.x, msg.y, msg.z, msg.w],
                    dtype=np.float32,
                )

            elif topic == TOPIC_ODOM:
                msg = rclpy.serialization.deserialize_message(data, Odometry)
                buf_speed = float(msg.twist.twist.linear.x)

            elif topic == TOPIC_CMD:
                msg = rclpy.serialization.deserialize_message(data, Twist)
                steer = float(msg.angular.z)
                throttle = float(msg.linear.x)
                buf_act = np.array([steer, throttle], dtype=np.float32)

            if (
                buf_img is not None
                and all(v is not None for v in buf_sonar.values())
                and buf_imu_raw is not None
                and buf_imu_ori is not None
                and buf_speed is not None
                and buf_act is not None
            ):
                sonar_vec = np.array(
                    [buf_sonar[t] for t in SONAR_TOPICS],
                    dtype=np.float32,
                )

                if is_valid(buf_speed, sonar_vec):
                    imu_vec = np.concatenate(
                        [buf_imu_ori, buf_imu_raw]
                    ).astype(np.float32)

                    imgs.append(preprocess_img(buf_img))
                    sonars.append(sonar_vec)
                    imus.append(imu_vec)
                    speeds.append([buf_speed])
                    acts.append(buf_act)

                buf_img = None
                buf_sonar = {topic: None for topic in SONAR_TOPICS}
                buf_imu_raw = None
                buf_imu_ori = None
                buf_speed = None
                buf_act = None

    imgs_arr = np.array(imgs, dtype=np.float32)
    sonars_arr = np.array(sonars, dtype=np.float32)
    imus_arr = np.array(imus, dtype=np.float32)
    speeds_arr = np.array(speeds, dtype=np.float32)
    acts_arr = np.array(acts, dtype=np.float32)

    print("Dataset size:", len(imgs_arr))

    os.makedirs("models", exist_ok=True)
    np.savez_compressed(
        OUT_PATH,
        img=imgs_arr,
        sonar=sonars_arr,
        imu=imus_arr,
        speed=speeds_arr,
        act=acts_arr,
    )

    print(f"Saved dataset to {OUT_PATH}")


if __name__ == "__main__":
    main()
