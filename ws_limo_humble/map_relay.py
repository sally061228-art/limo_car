#!/usr/bin/env python3
"""
rviz용 지도 중계: /map → /map_rviz
rviz가 켜지는 순간에 지도를 받으면 Jetson에서 rviz가 꺼지는 문제가 있어서,
rviz가 새로 붙으면 6초 기다렸다가 지도를 주고, 그 뒤로는 5초마다 다시 보낸다.
(위치추정·경로 계산은 원래 /map을 그대로 쓰므로 영향 없음)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

HOLD = 6.0      # rviz가 새로 붙은 뒤 지도를 보내기 전 기다리는 시간 [s]
PERIOD = 5.0    # 그 뒤 지도를 다시 보내는 간격 [s]


class MapRelay(Node):
    def __init__(self):
        super().__init__('map_relay')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        volatile = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.pub = self.create_publisher(OccupancyGrid, '/map_rviz', volatile)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.n_sub = 0          # 지금 붙어 있는 rviz 수
        self.hold_until = 0.0   # 이 시각 전에는 지도를 안 보냄
        self.last_sent = 0.0
        self.create_timer(0.5, self.tick)

    def on_map(self, msg):
        self.map = msg

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        n = self.pub.get_subscription_count()
        if n > self.n_sub:                    # rviz가 새로 켜짐 → 잠깐 기다림
            self.hold_until = now + HOLD
            self.last_sent = 0.0
        self.n_sub = n
        if self.map is None or n == 0 or now < self.hold_until:
            return
        if now - self.last_sent >= PERIOD:
            self.pub.publish(self.map)
            self.last_sent = now


def main():
    rclpy.init()
    rclpy.spin(MapRelay())


if __name__ == '__main__':
    main()
