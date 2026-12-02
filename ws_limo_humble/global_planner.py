#!/usr/bin/env python3
"""
global_planner.py  -  Global planner만 따로 실행하는 노드

eband_avoid.py, eband_planner.py와 같은 폴더에 두고 실행한다 (그 파일의 함수를 가져다 씀).

[하는 일]
 1) 저장된 지도(maps/m.yaml)와 로봇 위치를 받는다.
 2) A*로 한 바퀴 초기 경로 → Elastic Band로 최적화 (Q1과 같은 방법)
    - 이미 저장된 경로(eband_path.csv)가 지도보다 새것이면 그대로 불러온다 (Q2와 같음).
 3) 결과를 /global_path 토픽으로 계속 보낸다 → local_planner.py가 받아서 사용.
    RViz 표시용으로 /initial_path, /eband_path도 보낸다.

기본은 global path를 컨트롤러에 바로 보내서 주행한다 (회피 없음). local_planner.py와 같이 쓸 때는 -p drive:=false
"""
import math
import os

import numpy as np
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from tf2_ros import Buffer, TransformListener

from eband_planner import wall_distance, initial_loop, elastic_band, open_from_robot, path_length
from eband_avoid import load_map_file, map_yaml_from_loc, despeckle


def robot_pose(tf_buf, base_frame):
    """TF map -> base_link 로 로봇 위치 (x, y, yaw)"""
    try:
        t = tf_buf.lookup_transform('map', base_frame, rclpy.time.Time())
    except Exception:
        return None
    q = t.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return t.transform.translation.x, t.transform.translation.y, yaw


def to_path_msg(pts, stamp):
    msg = Path()
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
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


class GlobalPlanner(Node):
    def __init__(self):
        super().__init__('global_planner')
        dp = self.declare_parameter
        dp('base_frame', 'base_link')
        dp('inflate', 0.12); dp('eb_iters', 300); dp('eb_alpha', 0.25); dp('eb_beta', 0.04)
        dp('eb_rho0', 0.45); dp('min_clear', 0.15)
        dp('speckle', 0.03)       # 이 면적[m^2]보다 작은 지도 잡음 점은 지움
        dp('min_loop', 15.0)      # 한 바퀴 경로가 이보다 짧으면 다시 계산
        dp('use_saved', -1)       # 1: 저장 경로 사용, 0: 새로 계산, -1: 자동
        dp('map_yaml', '')
        dp('drive', True)         # false: 경로만 발행 (local_planner.py와 같이 쓸 때)
        dp('speed', 0.30)         # drive:=true일 때 최고속도 [m/s]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.global_pub = self.create_publisher(Path, '/global_path', latched)
        self.init_pub = self.create_publisher(Path, '/initial_path', 1)
        self.eb_pub = self.create_publisher(Path, '/eband_path', 1)
        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.follow = ActionClient(self, FollowPath, 'follow_path')

        self.done = False
        self.init_msg = self.eb_msg = None
        self.goal_handle = None
        self.driving = False
        self.start_time = None
        self.last_fb = 0.0
        self.create_timer(0.5, self.setup)
        self.create_timer(1.0, self.republish)
        self.get_logger().info('[GLOBAL] 지도와 로봇 위치 기다리는 중...')

    def p(self, name):
        return self.get_parameter(name).value

    def decide_saved(self, map_yaml):
        u = self.p('use_saved')
        if isinstance(u, bool):
            return u
        if u >= 0:
            return bool(u)
        if not (os.path.exists('eband_path.csv') and os.path.exists('initial_path.csv')):
            return False
        return os.path.getmtime('eband_path.csv') > os.path.getmtime(map_yaml)

    def republish(self):
        if self.eb_msg is None:
            return
        self.global_pub.publish(self.eb_msg)
        self.init_pub.publish(self.init_msg)
        self.eb_pub.publish(self.eb_msg)
        if self.driving:
            self.pub_limit()

    def pub_limit(self):
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = float(self.p('speed'))
        self.limit_pub.publish(msg)

    def setup(self):
        if self.done:
            return
        src = self.p('map_yaml') or map_yaml_from_loc()
        if not src:
            self.get_logger().error('[GLOBAL] 지도 파일 없음 (maps/m.yaml)', throttle_duration_sec=5.0)
            return
        pose = robot_pose(self.tf_buf, self.p('base_frame'))
        if pose is None:
            return
        self.done = True
        rx, ry, ryaw = pose
        self.get_logger().info(f'[GLOBAL] 지도 파일 사용: {src}')
        self.get_logger().info(f'[GLOBAL] 로봇 위치 ({rx:.2f}, {ry:.2f})')

        if self.decide_saved(src):
            eb = np.loadtxt('eband_path.csv', delimiter=',', skiprows=1)
            init = np.loadtxt('initial_path.csv', delimiter=',', skiprows=1)
            self.get_logger().info('[GLOBAL] 저장된 global path 불러옴 (eband_path.csv)')
        else:
            free, res, ox, oy = load_map_file(src)
            free = despeckle(free, max(1, int(self.p('speckle') / (res * res))))
            dist_m = wall_distance(free) * res
            init = None
            for inf in (self.p('inflate'), 0.18, 0.24, 0.08):
                try:
                    cand = initial_loop(free, dist_m, res, ox, oy, rx, ry, ryaw, inflate=inf)
                except RuntimeError:
                    continue
                if path_length(cand) >= self.p('min_loop'):
                    init = cand
                    break
            if init is None:
                self.get_logger().error('[GLOBAL] 한 바퀴 경로를 찾지 못함 - 로봇 위치를 확인하세요')
                return
            loop = elastic_band(init, dist_m, res, ox, oy,
                                iters=self.p('eb_iters'), alpha=self.p('eb_alpha'),
                                beta=self.p('eb_beta'), rho0=self.p('eb_rho0'),
                                min_clear=self.p('min_clear'))
            eb = open_from_robot(loop, rx, ry, ryaw)
            eb = np.vstack([[rx, ry], eb])
            np.savetxt('initial_path.csv', init, delimiter=',', header='x,y', comments='', fmt='%.4f')
            np.savetxt('eband_path.csv', eb, delimiter=',', header='x,y', comments='', fmt='%.4f')
            self.get_logger().info('[GLOBAL] A* + Elastic Band로 새로 계산, 저장: eband_path.csv')

        self.get_logger().info(f'[GLOBAL] A* {path_length(init):.2f} m -> Elastic Band {path_length(eb):.2f} m')
        stamp = self.get_clock().now().to_msg()
        self.init_msg = to_path_msg(init.tolist(), stamp)
        self.eb_msg = to_path_msg(eb.tolist(), stamp)
        self.republish()
        self.get_logger().info('[GLOBAL] /global_path 발행 중 (local_planner.py가 받아서 사용)')

        if not self.p('drive'):
            return
        if not self.follow.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('[GLOBAL] follow_path 없음 (컨트롤러 켜져 있나요?)')
            return
        self.driving = True
        self.pub_limit()
        goal = FollowPath.Goal()
        goal.path = self.eb_msg
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.start_time = self.get_clock().now()
        self.follow.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(self.on_accept)
        self.get_logger().info('[GLOBAL] global path만 컨트롤러에 전달 (회피 없음)')

    def on_accept(self, fut):
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            self.get_logger().error('[GLOBAL] 컨트롤러가 경로를 거부함')
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, fb):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_fb > 3.0:
            self.last_fb = now
            self.get_logger().info(f'[GLOBAL] 남은 거리 {fb.feedback.distance_to_goal:.2f} m, '
                                   f'속도 {fb.feedback.speed:.2f} m/s')

    def on_result(self, fut):
        self.driving = False
        status = fut.result().status
        t = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        if status == 4:
            self.get_logger().info(f'[GLOBAL] 완주! (SUCCEEDED) - 소요 시간: {t:.2f}초')
        else:
            self.get_logger().warn(f'[GLOBAL] 주행 종료 (status={status})')
        self.stop()

    def stop(self):
        if rclpy.ok():
            for _ in range(5):
                self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = GlobalPlanner()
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
