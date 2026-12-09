#!/bin/bash
# 경주: 경로 계산 → "Enter를 누르면 출발" 대기 → Enter = 출발 (5바퀴 + 장애물 회피 + E-stop 후 자동 재개)
cd "$(dirname "$0")"; source ./config.sh
source /opt/ros/humble/setup.bash
{ [ "$(whoami)" = wego ] && export ROS_LOCALHOST_ONLY=1 || export ROS_LOCALHOST_ONLY=0; }
python3 eband_avoid.py --ros-args -p use_saved:=0 -p avoid:=1 -p map_yaml:=$MAP \
  -p min_loop:=$MIN_LOOP -p laps:=$LAPS -p wait_enter:=true -p resume:=true \
  -p max_speed:=$MAX_SPEED -p slow_speed:=$SLOW_SPEED
