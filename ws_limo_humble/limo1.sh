#!/bin/bash
# LIMO 1 전용: ROS 2가 도커 안에서만 되므로 우리 이미지로 컨테이너를 켜고 그 안에서 작업
# (레포는 /home/agilex/Documents 아래에 clone 해 둘 것)
xhost +local: >/dev/null 2>&1
DIR=$(cd "$(dirname "$0")" && pwd)
sudo docker run -it --rm --name race --network host --ipc host --privileged \
  -v /dev:/dev -v /home/agilex/Documents:/home/agilex/Documents \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -e ROS_LOCALHOST_ONLY=1 \
  -w "$DIR" solip0442/roboracer-limo:latest bash -c "./up.sh; exec bash"
