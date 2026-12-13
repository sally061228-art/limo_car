#!/bin/bash
# rviz만 다시 켜기 (컨테이너 안에서): ./rviz.sh
cd "$(dirname "$0")"; pkill -9 rviz2 2>/dev/null; sleep 1
nohup rviz2 -d my.rviz > /tmp/limo_rviz.log 2>&1 &
echo "[rviz] 켜는 중... (지도는 6초쯤 뒤에 나타남)"
