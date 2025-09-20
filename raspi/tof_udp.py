#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import msgpack
import msgpack_numpy as m
import numpy as np
import zlib
from ArducamDepthCamera import (
    ArducamCamera,
    Connection,
    DeviceType,
    FrameType,
    Control,
    DepthData,
)

# UDP設定
UDP_IP = "192.168.10.100"  # Jetson NanoのIP
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# msgpack_numpyを有効化
m.patch()

# カメラ初期化
tof = ArducamCamera()
ret = tof.open(Connection.CSI, 0)
if ret != 0:
    raise RuntimeError(f"Failed to open camera: {ret}")
ret = tof.start(FrameType.DEPTH)
if ret != 0:
    raise RuntimeError(f"Failed to start camera: {ret}")

info = tof.getCameraInfo()
width = info.width
height = info.height if info.device_type == DeviceType.HQVGA else info.height // 10 - 1
fx = tof.getControl(Control.INTRINSIC_FX) / 100
fy = tof.getControl(Control.INTRINSIC_FY) / 100

print(f"Camera started: {width}x{height}")

try:
    while True:
        frame = tof.requestFrame(200)
        if frame is None or not isinstance(frame, DepthData):
            continue

        depth_buf = frame.depth_data
        confidence_buf = frame.confidence_data

        # 信頼度フィルタ
        depth_buf[confidence_buf < 30] = 0
        z = depth_buf / 1000.0  # mm → m
        z[z <= 0] = np.nan

        # ピクセル座標生成
        u = np.arange(width)
        v = np.arange(height)
        u, v = np.meshgrid(u, v)
        x = (u - width / 2) * z / fx
        y = (v - height / 2) * z / fy
        points = np.stack((x, y, z), axis=-1)

        # 無効点除去
        valid_points = points[~np.isnan(points).any(axis=-1)]

        # 1/4間引き + int16量子化（ミリ単位）
        sampled_points = valid_points[::4]
        quantized = (sampled_points * 1000).astype(np.int16)

        # msgpack構造化
        payload = {
            "frame_id": "sensor_frame",
            "points": quantized
        }
        packed = msgpack.packb(payload, use_bin_type=True)

        # zlib圧縮
        compressed = zlib.compress(packed)

        # UDP送信（サイズチェック）
        if len(compressed) < 65000:
            sock.sendto(compressed, (UDP_IP, UDP_PORT))
        else:
            print(f"Skipped frame: compressed size = {len(compressed)} bytes")

        tof.releaseFrame(frame)

except KeyboardInterrupt:
    print("Stopping...")
    tof.stop()
    tof.close()
