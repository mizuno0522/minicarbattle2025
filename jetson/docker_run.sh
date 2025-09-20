#!/bin/bash
HOST_MOUNT_PATH=/home/jetson/ros_ws
DOCKER_MOUNT_PATH=/ros_ws
docker run \
  -it \
  -v $HOST_MOUNT_PATH:$DOCKER_MOUNT_PATH \
  --device /dev/i2c-1:/dev/i2c-1 \
  --runtime nvidia \
  --network=host \
  dustynv/ros:foxy-ros-base-l4t-r32.6.1
