#!/bin/bash
python3 tof_udp.py&
python3 lidar_udp.py&
python3 odometry_udp.py &
