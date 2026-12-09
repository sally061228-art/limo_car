#!/bin/bash
# 상태 확인: control_mode, /odom, /scan, 위치(map→base_link)
source /opt/ros/humble/setup.bash; { [ "$(whoami)" = wego ] && export ROS_LOCALHOST_ONLY=1 || export ROS_LOCALHOST_ONLY=0; }
source ./config.sh 2>/dev/null
echo -n "control_mode: "; timeout 5 ros2 topic echo /limo_status --once 2>/dev/null | awk '/control_mode/{print $2}'
echo -n "/odom: "; timeout 6 ros2 topic echo /odom --once >/dev/null 2>&1 && echo OK || echo 없음
echo -n "/scan: "; timeout 6 ros2 topic echo /scan --once >/dev/null 2>&1 && echo OK || echo 없음
echo -n "위치: "; timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -m1 Translation || echo "없음 (2D Pose Estimate 필요)"
