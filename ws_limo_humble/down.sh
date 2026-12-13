#!/bin/bash
# 전부 끄기
for p in map_relay.py safety_gate.py odom_tf.py rviz2 eband_avoid.py controller.py controller_server lifecycle_manager amcl map_server \
         localization_launch clock_pub.py cmd2ack.py teleop_launch limo_ackerman_base \
         "lib/limo_base/limo_base" ekf_node ydlidar component_container robot_state_publisher \
         static_transform_publisher joint_state_publisher; do
  pkill -f "$p"
done
echo "[down] 전부 종료"
