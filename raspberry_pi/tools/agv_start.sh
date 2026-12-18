#!/bin/bash
set -e
# Wait up to 20s for IPv4 address on wlan0
for i in $(seq 1 20); do
  IP=$(hostname -I | awk "{print \$1}")
  if [ -n "$IP" ]; then break; fi
  sleep 1
done
source /opt/ros/noetic/setup.bash
source /home/agv_robot/robot_ws/rosmaster_pi.sh
source /home/agv_robot/robot_ws/devel/setup.bash
exec roslaunch agv_diff agv_master.launch use_lidar:=true initial_mode:=nav
