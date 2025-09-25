#!/bin/bash
HOST_MOUNT_PATH=/home/jetson/ros_ws
DOCKER_MOUNT_PATH=/ros_ws
docker run \
  -it \
  -v $HOST_MOUNT_PATH:$DOCKER_MOUNT_PATH \
  --runtime=nvidia \
  --device=/dev/i2c-1 \
  --device=/dev/video0 \
  --device=/dev/nvhost-isp \
  --device=/dev/nvhost-vi \
  --device=/dev/nvhost-vic \
  --device=/dev/nvhost-nvdec \
  --device=/dev/nvhost-ctrl \
  --device=/dev/nvhost-gpu \
  --device=/dev/nvhost-as-gpu \
  --device=/dev/nvmap \
  --device=/dev/nvhost-ctxsw-gpu \
  --network=host \
  --volume /tmp/argus_socket:/tmp/argus_socket \
  mizuno0522/foxy-ros-base:20250923
