#!/bin/bash
echo "slam_toolboxを起動"
ros2 run slam_toolbox sync_slam_toolbox_node \
  --ros-args \
  -p base_frame:=base_link \
  -p odom_frame:=odom \
  -p use_sim_time:=true
