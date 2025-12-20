#!/bin/bash
ros2 run rqt_plot rqt_plot \
  /sonar/front_center/range \
  /sonar/front_left/range \
  /sonar/front_right/range \
  /cmd_vel/linear/x \
  /cmd_vel/angular/z
