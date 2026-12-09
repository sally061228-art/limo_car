#!/bin/bash
# 시험용 원클릭 시작: 로봇 종류(PRO/LIMO1) 자동 구분 → 준비 완료까지
# 사용: ~/Documents/roboracer-limo/start.sh   (끝나면 rviz에서 2D Pose Estimate → ./race.sh)
WS="$(cd "$(dirname "$0")" && pwd)/ws_limo_humble"
IMG=solip0442/roboracer-limo:latest
if [ "$(whoami)" = "agilex" ]; then
  echo "[start] LIMO 1 → 도커 컨테이너에서 실행"
  sudo docker pull $IMG || { sudo docker login -u solip0442 && sudo docker pull $IMG; }
  OTHERS=$(sudo docker ps -q); [ -n "$OTHERS" ] && sudo docker stop $OTHERS
  cd "$WS" && ./limo1.sh
else
  echo "[start] LIMO PRO → 로봇에서 바로 실행"
  cd "$WS" && ./up.sh && exec bash
fi
