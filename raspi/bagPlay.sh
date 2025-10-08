#!/bin/bash

if [ $# -ne 3 ]; then
  echo "使用方法: <地点名> <X座標> <Y座標>"
  exit 1
fi

POINT_NAME="$1"
X="$2"
Y="$3"

echo "地点${POINT_NAME}の位置を map → base_link に設定: (${X}, ${Y})"
# TF: map → base_link
ros2 run tf_node tf_node.py $X $Y &
sleep 1

echo "scan_point_${POINT_NAME} を再生中..."
ros2 bag play bag/scan_point_${POINT_NAME}

# TFプロセスを終了
pkill -f tf_node.py
