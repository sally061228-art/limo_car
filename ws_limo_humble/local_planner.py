#!/usr/bin/env python3
"""
local_planner.py  -  Local planner만 따로 실행하는 노드

eband_avoid.py, eband_planner.py와 같은 폴더에 두고 실행한다 (LocalAvoider를 그대로 가져다 씀).

[두 가지 모드]
 A) global 모드 : global_planner.py가 보내는 /global_path를 받으면
                  그 경로를 따라가다가 장애물이 보이면 그 구간만 local path(A* + Elastic Band)로 우회.
                  (= q2.py와 같은 동작)
 B) 단독 모드   : global path 없이 RViz 'Publish Point'로 찍은 점(/clicked_point)까지
                  벽과 장애물을 피하는 local path를 만들어 간다.
                  가는 도중 새 장애물이 보이면 다시 우회 경로를 만든다.

만든 경로는 Nav2 controller_server의 follow_path로 보낸다 (컨트롤러는 따로 실행).
"""
import math

import numpy as np
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, Point
from visualization_msgs.msg import Marker
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from tf2_ros import Buffer, TransformListener

from eband_planner import wall_distance, path_length
from eband_avoid import (LocalAvoider, load_map_file, map_yaml_from_loc, despeckle,
                         arc_length, resample_open)


def plan_to_goal(av, rx, ry, ryaw, gx, gy):
    """단독 모드: 로봇 → 목표점까지 local A* + Elastic Band (벽 + 지금 보이는 장애물 회피)
    직선 경로를 임시 기준으로 두고, 그 끝까지를 LocalAvoider.plan()의 우회 구간으로 계산한다."""
    line = resample_open(np.array([[rx, ry], [gx, gy]], dtype=float), 0.1)
    av.set_path(line)
    old = av.prm['rejoin']
    av.prm['rejoin'] = 1e3                    # 합류점 = 목표점
    try:
        local = av.plan(rx, ry, ryaw, av.obstacles(), 0)
    finally:
        av.prm['rejoin'] = old
    return local


class LocalPlanner(Node):
    def __init__(self):
        super().__init__('local_planner')
        dp = self.declare_parameter
        dp('base_frame', 'base_link')
        dp('map_yaml', '')
        dp('speckle', 0.03)
        # 장애물 인식 / 회피 (eband_avoid.py 54.90초 설정과 같음)
        dp('scan_range', 4.0); dp('wall_gap', 0.15); dp('obs_confirm', 2.0); dp('obs_decay', 0.85)
        dp('check_len', 4.0); dp('obs_clear', 0.20); dp('obs_inflate', 0.22); dp('local_inflate', 0.17)
        dp('rejoin', 1.5); dp('obs_depth', 0.45); dp('commit', 0.65)
        dp('local_alpha', 0.25); dp('local_beta', 0.04); dp('local_rho', 0.6)
        dp('slow_speed', 0.30)    # global 모드: 장애물 근접 구간 최고속도 [m/s]
        dp('slow_distance', 0.8)  # 장애물과 이 거리 안일 때만 감속 [m]
        dp('goal_speed', 0.30)    # 단독 모드 최고속도 [m/s]
        dp('finish_extra', 1.0)   # global 모드: 출발선 너머까지 경로 연장 [m]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, '/global_path', self.on_global, latched)
        self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.local_pub = self.create_publisher(Path, '/local_path', 1)
        self.follow_pub = self.create_publisher(Path, '/following_path', 1)
        self.obs_pub = self.create_publisher(Marker, '/obstacles', 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.follow = ActionClient(self, FollowPath, 'follow_path')

        self.av = None
        self.mode = None            # None / 'global' / 'goal'
        self.pending_global = None
        self.finish_ext = None
        self.goal_handle = None
        self.seq = 0
        self.driving = False
        self.safety_stopped = False
        self.slow = None
        self.start_time = None
        self.n_replan = 0
        self.last_fb = 0.0
        self.create_timer(0.5, self.setup)
        self.create_timer(0.1, self.loop)
        self.get_logger().info('[LOCAL] 지도 읽는 중...')

    def p(self, name):
        return self.get_parameter(name).value

    # ---------------------------------------------------- 준비: 지도 읽기
    def setup(self):
        if self.av is not None:
            return
        src = self.p('map_yaml') or map_yaml_from_loc()
        if not src:
            self.get_logger().error('[LOCAL] 지도 파일 없음 (maps/m.yaml)', throttle_duration_sec=5.0)
            return
        free, res, ox, oy = load_map_file(src)
        known_dist = wall_distance(free) * res
        free = despeckle(free, max(1, int(self.p('speckle') / (res * res))))
        dist_m = wall_distance(free) * res
        prm = dict(local_inflate=self.p('local_inflate'), obs_inflate=self.p('obs_inflate'),
                   obs_clear=self.p('obs_clear'), wall_gap=self.p('wall_gap'),
                   obs_confirm=self.p('obs_confirm'), obs_decay=self.p('obs_decay'),
                   check_len=self.p('check_len'), rejoin=self.p('rejoin'), commit=self.p('commit'),
                   obs_depth=self.p('obs_depth'),
                   margin=1.5, start_ahead=0.25, ignore_near=0.4, ds=0.1, decay=0.15,
                   wall_weight=5.0, obs_weight=8.0,
                   eb_iters=80, eb_alpha=self.p('local_alpha'), eb_beta=self.p('local_beta'), eb_rho0=0.45,
                   obs_rho0=self.p('local_rho'))
        self.av = LocalAvoider(free, dist_m, res, ox, oy, prm, known_dist)
        self.get_logger().info(f'[LOCAL] 지도 파일 사용: {src}')
        self.get_logger().info('[LOCAL] 준비 완료 - /global_path를 기다리거나, '
                               'RViz Publish Point로 목표점을 찍으면 단독 모드로 출발')

    def robot_pose(self):
        try:
            t = self.tf_buf.lookup_transform('map', self.p('base_frame'), rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def to_path_msg(self, pts):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(pts):
            j = min(i + 1, len(pts) - 1)
            k = max(j - 1, 0)
            yaw = math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0])
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z = math.sin(yaw / 2)
            ps.pose.orientation.w = math.cos(yaw / 2)
            msg.poses.append(ps)
        return msg

    # ---------------------------------------------------- 모드 A: global path 받기
    def on_global(self, msg):
        if self.mode == 'global' or len(msg.poses) < 2:
            return
        self.pending_global = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses])

    def start_global(self):
        pts = self.pending_global
        self.pending_global = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.mode = 'global'
        self.safety_stopped = False
        self.slow = None
        self.av.set_path(pts)
        self.av.clear_now = self.av.prm['obs_clear']
        extra = self.p('finish_extra')
        s = arc_length(pts)
        self.finish_ext = pts[s <= extra] if extra > 0 else None
        self.get_logger().info(f'[LOCAL] /global_path 받음 ({path_length(pts):.2f} m) → '
                               'global path 따라가며 장애물만 우회')
        self.set_slow(False)
        self.begin_drive()

    # ---------------------------------------------------- 모드 B: 단독 (목표점)
    def on_point(self, msg):
        if self.av is None:
            return
        if self.mode == 'global':
            self.get_logger().warn('[LOCAL] global 모드로 주행 중 - 목표점 무시')
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn('[LOCAL] 로봇 위치를 모름 (Localization 켜져 있나요?)')
            return
        rx, ry, ryaw = pose
        gx, gy = msg.point.x, msg.point.y
        self.get_logger().info(f'[LOCAL] 단독 모드: 목표점 ({gx:.2f}, {gy:.2f})까지 local path 계산')
        local = plan_to_goal(self.av, rx, ry, ryaw, gx, gy)
        if local is None:
            self.get_logger().error('[LOCAL] 목표점까지 경로를 찾지 못함 - 조금 더 가까운 곳을 찍어 보세요')
            return
        self.mode = 'goal'
        self.safety_stopped = False
        self.finish_ext = None
        self.n_replan += 1
        self.local_pub.publish(self.to_path_msg(local.tolist()))
        self.get_logger().info(f'[LOCAL] local path #{self.n_replan} ({path_length(local):.2f} m)')
        self.pub_limit(self.p('goal_speed'))
        self.begin_drive()

    def begin_drive(self):
        if not self.follow.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('[LOCAL] follow_path 없음 (컨트롤러 켜져 있나요?)')
            self.mode = None
            return
        self.driving = True
        self.start_time = self.get_clock().now()
        self.send(self.av.remaining())
        self.get_logger().info('[LOCAL] 컨트롤러에 경로 전달, 출발!')

    # ---------------------------------------------------- 장애물 인식
    def on_scan(self, msg):
        if self.av is None:
            return
        try:
            t = self.tf_buf.lookup_transform('map', msg.header.frame_id, msg.header.stamp,
                                             timeout=Duration(seconds=0.05))
        except Exception:
            return
        rg = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(rg))
        ok = np.isfinite(rg) & (rg > max(msg.range_min, 0.05)) & (rg < min(msg.range_max, self.p('scan_range')))
        rg, ang = rg[ok], ang[ok]
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = rg * np.cos(ang), rg * np.sin(ang)
        cy, sy = math.cos(yaw), math.sin(yaw)
        pts = np.column_stack([t.transform.translation.x + cy * lx - sy * ly,
                               t.transform.translation.y + sy * lx + cy * ly])
        self.av.add_scan(pts, (t.transform.translation.x, t.transform.translation.y))

    # ---------------------------------------------------- 충돌 검사 + local path
    def loop(self):
        if self.av is None:
            return
        if self.pending_global is not None and self.robot_pose() is not None:
            self.start_global()
        self.pub_obstacles(self.av.obstacles())
        if self.safety_stopped:
            self.cmd_pub.publish(Twist())
            return
        if self.mode is None or not self.driving:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose
        av = self.av
        av.update_progress(rx, ry)
        if self.finish_ext is not None:
            s_all = arc_length(av.path)
            if s_all[av.idx] > 0.5 * s_all[-1]:
                av.path = np.vstack([av.path, self.finish_ext])
                self.finish_ext = None
                self.get_logger().info('[LOCAL] 절반 통과 → 결승선 너머까지 경로 연장')
                self.send(av.remaining())
        obs = av.obstacles()
        near_obstacle = (len(obs) > 0 and
                         float(np.min(np.hypot(obs[:, 0] - rx, obs[:, 1] - ry))) < self.p('slow_distance'))
        if self.mode == 'global':
            self.set_slow(av.detour_end is not None and near_obstacle)
        hit = av.find_collision(obs)
        if hit is None:
            return
        local = av.plan(rx, ry, ryaw, obs, hit)
        if local is None:
            self.safety_stopped = True
            self.seq += 1
            self.driving = False
            self.mode = None
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.cmd_pub.publish(Twist())
            self.get_logger().error('[LOCAL] 우회 경로 생성 실패 → 정지')
            return
        self.n_replan += 1
        self.get_logger().info(f'[LOCAL] 장애물 감지 → local path #{self.n_replan} ({path_length(local):.2f} m)')
        self.local_pub.publish(self.to_path_msg(local.tolist()))
        if self.mode == 'global':
            self.set_slow(near_obstacle)
        self.send(av.remaining())

    def pub_limit(self, v):
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = float(v)          # 0 = 제한 없음
        self.limit_pub.publish(msg)

    def set_slow(self, slow):
        if slow == self.slow:
            return
        self.slow = slow
        self.pub_limit(self.p('slow_speed') if slow else 0.0)
        if slow:
            self.get_logger().info(f'[LOCAL] 장애물 근접 → 속도 제한 {self.p("slow_speed"):.2f} m/s')
        else:
            self.get_logger().info('[LOCAL] 장애물과 거리 확보 → 속도 제한 해제')

    def pub_obstacles(self, obs):
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'obstacles', 0, Marker.POINTS, Marker.ADD
        mk.scale.x = mk.scale.y = 0.06
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.0, 1.0, 1.0
        mk.pose.orientation.w = 1.0
        mk.points = [Point(x=float(x), y=float(y)) for x, y in obs]
        self.obs_pub.publish(mk)

    # ---------------------------------------------------- 컨트롤러로 경로 보내기
    def send(self, pts):
        self.seq += 1
        seq = self.seq
        goal = FollowPath.Goal()
        goal.path = self.to_path_msg(pts.tolist())
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.follow_pub.publish(goal.path)
        fut = self.follow.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(lambda f: self.on_accept(f, seq))

    def on_accept(self, fut, seq):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('[LOCAL] 컨트롤러가 경로를 거부함')
            return
        if seq == self.seq:
            self.goal_handle = gh
        else:
            gh.cancel_goal_async()
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_feedback(self, fb):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_fb > 3.0:
            self.last_fb = now
            self.get_logger().info(f'[LOCAL] 남은 거리 {fb.feedback.distance_to_goal:.2f} m, '
                                   f'속도 {fb.feedback.speed:.2f} m/s')

    def on_result(self, fut, seq):
        if seq != self.seq:
            return
        status = fut.result().status
        t = ((self.get_clock().now() - self.start_time).nanoseconds * 1e-9
             if self.start_time is not None else float('nan'))
        if status == 4:
            word = '완주!' if self.mode == 'global' else '목표점 도착!'
            self.get_logger().info(f'[LOCAL] {word} (SUCCEEDED) - 소요 시간: {t:.2f}초')
        else:
            self.get_logger().warn(f'[LOCAL] 주행 종료 (status={status})')
        self.driving = False
        if self.mode == 'goal':
            self.mode = None                # 다음 목표점을 다시 찍을 수 있게
        self.stop()

    def stop(self):
        if rclpy.ok():
            for _ in range(5):
                self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = LocalPlanner()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
