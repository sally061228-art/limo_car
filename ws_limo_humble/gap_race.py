#!/usr/bin/env python3
"""
race.py - 지도 없이 라이다만 보고 달리는 가장 단순한 레이서 (Follow-the-Gap)

  - 앞쪽에서 가장 넓게 뚫린 곳(gap)으로 핸들을 꺾는다 → 벽/정적·동적 장애물(상대 차) 자동 회피
  - 가장 가까운 점 주변을 '버블'로 지워서 장애물에 붙지 않게 한다
  - 앞이 막히면 잠깐 후진했다가 다시 간다
  - E-stop(레버) 동안엔 차가 우리 명령을 무시할 뿐, 이 코드는 계속 계산만 함
    → 레버를 되돌리면 그 자리·그 방향에서 바로 다시 길을 찾아감 (지도/위치 필요 없음)
  - Enter를 누르면 출발, /odom으로 바퀴 수를 셈

실행: python3 race.py --ros-args -p laps:=5 -p max_speed:=0.4 -p slow_speed:=0.2
"""
import math, threading, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class Racer(Node):
    def __init__(s):
        super().__init__('racer')
        P = lambda n, v: s.declare_parameter(n, v).value
        s.vmax = P('max_speed', 0.40)      # 직선 속도
        s.vmin = P('slow_speed', 0.20)     # 커브/장애물 근처 속도
        s.laps = P('laps', 5)
        s.lap_min = P('lap_min', 5.0)      # 한 바퀴 최소 거리(m) - 트랙 둘레의 절반쯤
        s.wb = P('wheelbase', 0.20)
        s.max_steer = P('max_steer', 0.45) # rad
        s.fov = math.radians(P('fov_deg', 100.0))  # 앞쪽 좌우로 볼 각도
        s.bubble = P('bubble', 0.30)       # 장애물에서 띄울 거리(m)
        s.gap_th = P('gap_dist', 0.8)      # 이보다 멀면 '뚫린 곳'
        s.look = P('max_look', 3.0)
        s.stop_d = P('stop_dist', 0.22)    # 앞이 이보다 가까우면 후진
        s.offset = math.radians(P('scan_offset_deg', 0.0))  # 라이다 정면이 틀어져 있으면 보정

        s.pub = s.create_publisher(Twist, '/cmd_vel', 10)
        s.create_subscription(LaserScan, '/scan', s.on_scan, qos_profile_sensor_data)
        s.create_subscription(Odometry, '/odom', s.on_odom, 10)

        s.go = False; s.done = False; s.got_scan = False
        s.pos = None; s.last = None; s.dist = 0.0; s.mark = 0.0; s.start = None; s.lap = 0
        s.steer = 0.0; s.blocked_since = None; s.back_until = 0.0; s.back_steer = 0.0
        threading.Thread(target=s.wait_enter, daemon=True).start()

    # ---------- 출발 ----------
    def wait_enter(s):
        while not s.got_scan:
            time.sleep(0.2)
        s.get_logger().info('========== 준비 완료: Enter를 누르면 출발 ==========')
        input()
        s.start = s.pos; s.dist = 0.0; s.mark = 0.0; s.go = True
        s.get_logger().info('출발!')

    # ---------- 바퀴 수 ----------
    def on_odom(s, m):
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        if s.go and s.last is not None:
            s.dist += math.hypot(p[0] - s.last[0], p[1] - s.last[1])
            if s.start is None:
                s.start = p
            near = math.hypot(p[0] - s.start[0], p[1] - s.start[1]) < 0.6
            if near and s.dist - s.mark > s.lap_min:
                s.lap += 1; s.mark = s.dist
                s.get_logger().info(f'========== {s.lap}바퀴 완료 ==========')
                if s.lap >= s.laps:
                    s.done = True
                    s.get_logger().info('========== 목표 바퀴 완료: 정지 ==========')
        s.last = p; s.pos = p

    # ---------- 주행 ----------
    def on_scan(s, msg):
        s.got_scan = True
        if not s.go or s.done:
            s.pub.publish(Twist()); return

        r = np.array(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment + s.offset
        a = (a + math.pi) % (2 * math.pi) - math.pi
        r[~np.isfinite(r) | (r < msg.range_min)] = s.look   # 반사 없음 = 멀다
        m = np.abs(a) <= s.fov
        a, d = a[m], np.minimum(r[m], s.look)
        o = np.argsort(a); a, d = a[o], d[o]
        if len(d) < 10:
            return
        d = np.convolve(d, np.ones(5) / 5, 'same')
        front = float(np.min(d[np.abs(a) < 0.35]))   # 정면 ±20°

        now = time.time()
        # 막힘 → 후진
        if now < s.back_until:
            s.send(-s.vmin, s.back_steer); return
        if front < s.stop_d:
            s.blocked_since = s.blocked_since or now
            if now - s.blocked_since > 0.8:
                s.back_until = now + 1.0
                s.back_steer = -math.copysign(s.max_steer, s.steer or 1.0)
                s.blocked_since = None
                s.get_logger().info('앞이 막힘 → 후진')
            s.send(0.0, s.steer); return
        s.blocked_since = None

        # 가장 가까운 점 주변 지우기(버블)
        i = int(np.argmin(d))
        half = math.atan2(s.bubble, max(d[i], 0.05))
        d2 = d.copy(); d2[np.abs(a - a[i]) < half] = 0.0

        # 가장 긴 '뚫린 구간' 찾기
        free = d2 > s.gap_th
        best, cur, bs = (0, -1), None, 0
        for k, f in enumerate(free):
            if f and cur is None: cur = k
            if (not f or k == len(free) - 1) and cur is not None:
                e = k if f else k - 1
                if e - cur > best[1] - best[0]: best = (cur, e)
                cur = None
        if best[1] < 0:
            target = a[int(np.argmax(d2))]
        else:
            seg = slice(best[0], best[1] + 1)
            far = a[seg][int(np.argmax(d2[seg]))]
            mid = 0.5 * (a[best[0]] + a[best[1]])
            target = 0.5 * (far + mid)

        steer = float(np.clip(target, -s.max_steer, s.max_steer))
        s.steer = 0.6 * s.steer + 0.4 * steer
        v = s.vmax if (abs(s.steer) < 0.15 and front > 1.2) else s.vmin
        s.send(v, s.steer)

    def send(s, v, steer):
        t = Twist(); t.linear.x = float(v)
        t.angular.z = float(v * math.tan(steer) / s.wb) if v != 0 else 0.0
        s.pub.publish(t)


def main():
    rclpy.init(); n = Racer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.pub.publish(Twist()); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
