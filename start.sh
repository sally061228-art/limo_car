#!/bin/bash
# 시험용 원클릭 시작: 도커 이미지 받기(온라인일 때) → 다른 컨테이너 끄기 → 우리 컨테이너 안에서 up.sh
# 사용: ./start.sh            (도커로 실행 - 시험 방식)
#       ./start.sh native     (도커 없이 바로 - 연습용)
WS="$(cd "$(dirname "$0")" && pwd)/ws_limo_humble"
IMG=solip0442/roboracer-limo:latest
if [ "$1" = native ]; then
  cd "$WS" && ./up.sh && exec bash
fi
if ! timeout 600 sudo docker pull $IMG; then                  # 온라인이면 최신 이미지로 갱신
  if sudo docker image inspect $IMG >/dev/null 2>&1; then     # 오프라인이어도 받아둔 이미지가 있으면 진행
    echo "[start] 이미지 받기 실패(Wi-Fi 꺼짐?) → 받아둔 이미지로 실행"
  else
    echo "[start] 이미지가 없음: Wi-Fi 켜고 다시 실행하세요"; exit 1
  fi
fi
OTHERS=$(sudo docker ps -q); [ -n "$OTHERS" ] && sudo docker stop $OTHERS   # 다른 사람 컨테이너는 끄기만(삭제 X)
cd "$WS" && exec ./docker.sh
