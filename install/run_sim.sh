xhost +local:root
HOST_MOUNT_PATH=/media/ubuntu/SSD_M2/AutowareData
DOCKER_MOUNT_PATH=/home/autoware/AutowareData
docker run -it \
  -v $HOST_MOUNT_PATH:$DOCKER_MOUNT_PATH \
  --net=host \
  --privileged \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  autoware/autoware:1.14.0-melodic
