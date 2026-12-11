FROM yspark98/limo1_humble:latest
RUN apt-get update && apt-get install -y \
    ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
    python3-numpy python3-yaml ros-humble-rviz2 ros-humble-ackermann-msgs \
 && rm -rf /var/lib/apt/lists/*
COPY ws_limo_humble /root/roboracer-limo/ws_limo_humble
