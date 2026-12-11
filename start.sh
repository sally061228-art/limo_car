#!/bin/bash
# 시험용 원클릭 시작 (PRO / LIMO 1 공통): 도커 이미지 받기 → 컨테이너 안에서 준비
# 사용: ./start.sh            (도커로 실행 - 시험 방식)
#       ./start.sh native     (PRO에서 도커 없이 바로 - 연습용)
WS="$(cd "$(dirname "$0")" && pwd)/ws_limo_humble"
IMG=solip0442/roboracer-limo:latest
if [ "$1" = native ]; then
  cd "$WS" && ./up.sh && exec bash
fi
sudo docker pull $IMG || { sudo docker login -u solip0442 && sudo docker pull $IMG; }
OTHERS=$(sudo docker ps -q); [ -n "$OTHERS" ] && sudo docker stop $OTHERS
cd "$WS" && ./docker.sh
