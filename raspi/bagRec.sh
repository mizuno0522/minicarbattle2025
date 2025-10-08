#!/bin/bash

POINT_NAME="$1"
DURATION="${2:-10}"

ros2 bag record /scan /tf /tf_static -o "./bag/scan_point_${POINT_NAME}" &
RECORD_PID=$!

sleep $DURATION
echo "停止: scan_point_${POINT_NAME} (PID: $RECORD_PID)"
kill $RECORD_PID
