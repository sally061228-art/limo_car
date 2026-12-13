#!/usr/bin/env python3
"""
eband_planner.py  -  Elastic Band 기반 Global Path Planner (경유점 없음)

[전체 흐름]
 1) /map (slam_toolbox가 내보내는 지도)과 로봇 현재 위치(TF map->base_link)를 받는다.
 2) 초기 경로: 로봇 바로 뒤에 '가상 벽'을 세우고, 로봇 위치 -> 가상 벽 뒤쪽 지점까지
    A*로 경로를 찾는다. 뒤로 가는 지름길이 막혀 있으니 트랙을 한 바퀴 도는 경로가 나온다.
 3) Elastic Band 최적화: 초기 경로를 고무줄(점들의 띠)로 보고 두 힘으로 반복 수정한다.
      - 내부 힘(수축력): 이웃 점 쪽으로 당겨서 경로를 짧고 부드럽게 만든다.
      - 외부 힘(반발력): 벽에 가까울수록 벽 반대쪽으로 밀어서 안전거리를 유지한다.
    두 힘이 균형을 이루는 곳이 최종 global path.
 4) /initial_path(초기 경로), /eband_path(최적화 경로)를 RViz에 표시하고,
    Nav2 controller_server의 follow_path 액션으로 보내서 Pure Pursuit가 따라가게 한다.
"""
import math
import heapq
from collections import deque

import numpy as np
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from tf2_ros import Buffer, TransformListener


# ============================================================ 지도 처리
def wall_distance(free):
    """각 칸에서 가장 가까운 벽(갈 수 없는 칸)까지의 거리 [칸 단위] - BFS"""
    h, w = free.shape
    INF = 1 << 30
    dist = [INF] * (h * w)
    q = deque()
    for idx in np.flatnonzero(~free.ravel()).tolist():
        dist[idx] = 0
        q.append(idx)
    while q:
        idx = q.popleft()
        d = dist[idx] + 1
        r, c = divmod(idx, w)
        if r > 0 and dist[idx - w] > d:
            dist[idx - w] = d; q.append(idx - w)
        if r < h - 1 and dist[idx + w] > d:
            dist[idx + w] = d; q.append(idx + w)
        if c > 0 and dist[idx - 1] > d:
            dist[idx - 1] = d; q.append(idx - 1)
        if c < w - 1 and dist[idx + 1] > d:
            dist[idx + 1] = d; q.append(idx + 1)
    return np.array(dist, dtype=np.float32).reshape(h, w)


# ============================================================ 1단계: 초기 경로 (A*)
def astar(cost, start, goal):
    """cost: 칸별 이동 비용 (inf = 못 지나감), start/goal: (row, col)"""
    h, w = cost.shape
    cl = cost.ravel().tolist()
    s, g = start[0] * w + start[1], goal[0] * w + goal[1]
    gr, gc = goal
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    gscore = {s: 0.0}
    came = {}
    closed = set()
    heap = [(0.0, s)]
    while heap:
        _, cur = heapq.heappop(heap)
        if cur == g:
            break
        if cur in closed:
            continue
        closed.add(cur)
        r, c = divmod(cur, w)
        gcur = gscore[cur]
        for dr, dc, step in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w):
                continue
            n = nr * w + nc
            cn = cl[n]
            if cn == math.inf:
                continue
            ng = gcur + step * cn
            if ng < gscore.get(n, math.inf):
                gscore[n] = ng
                came[n] = cur
                heapq.heappush(heap, (ng + math.hypot(nr - gr, nc - gc), n))
    else:
        return None
    out = [g]
    while out[-1] != s:
        out.append(came[out[-1]])
    out.reverse()
    return out


def snap_to_free(cost, rc, max_r=30):
    """점이 못 가는 칸에 있으면 가장 가까운 갈 수 있는 칸으로 옮김"""
    h, w = cost.shape
    r0, c0 = rc
    if 0 <= r0 < h and 0 <= c0 < w and cost[r0, c0] != np.inf:
        return rc
    best, bd = None, 1e18
    for r in range(max(0, r0 - max_r), min(h, r0 + max_r + 1)):
        for c in range(max(0, c0 - max_r), min(w, c0 + max_r + 1)):
            if cost[r, c] != np.inf:
                d = (r - r0) ** 2 + (c - c0) ** 2
                if d < bd:
                    best, bd = (r, c), d
    return best


def initial_loop(free, dist_m, res, ox, oy, rx, ry, ryaw,
                 inflate=0.12, wall_weight=5.0, decay=0.15,
                 wall_back=0.3, goal_back=0.6, wall_angle=0.0, wall_max=5.0):
    """로봇 뒤에 가상 벽을 세우고 A*로 한 바퀴 경로를 만든다. 반환: (N,2) 월드 좌표"""
    h, w = free.shape
    # 벽에 가까울수록 비싼 비용 -> 경로가 트랙 가운데로 생김
    cost = 1.0 + wall_weight * np.exp(-(dist_m - inflate) / decay)
    cost[dist_m < inflate] = np.inf

    def to_rc(x, y):
        return int((y - oy) / res), int((x - ox) / res)

    # --- 가상 벽: 로봇 뒤 wall_back 위치에서 진행 방향에 수직으로, 양쪽 벽에 닿을 때까지
    fx, fy = math.cos(ryaw), math.sin(ryaw)      # 앞 방향
    a = math.radians(wall_angle)                 # 가상 벽을 수직에서 이만큼 기울임 (벽 끝 출발 대응)
    px, py = -fy * math.cos(a) - fx * math.sin(a), fx * math.cos(a) - fy * math.sin(a)
    bx, by = rx - wall_back * fx, ry - wall_back * fy
    for sign in (1, -1):
        t = 0.0
        while t < wall_max:
            r, c = to_rc(bx + sign * t * px, by + sign * t * py)
            if not (0 <= r < h and 0 <= c < w) or not free[r, c]:
                break
            cost[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = np.inf   # 3x3로 두껍게(대각선 새는 것 방지)
            t += res * 0.5

    start = snap_to_free(cost, to_rc(rx, ry))
    goal = snap_to_free(cost, to_rc(rx - goal_back * fx, ry - goal_back * fy))
    if start is None or goal is None:
        raise RuntimeError('시작/목표 지점 근처에 갈 수 있는 칸이 없음')
    cells = astar(cost, start, goal)
    if cells is None:
        raise RuntimeError('한 바퀴 경로를 찾지 못함 (inflate 값을 줄여보세요)')
    rows, cols = np.divmod(np.array(cells), w)
    return np.column_stack([ox + (cols + 0.5) * res, oy + (rows + 0.5) * res])


# ============================================================ 2단계: Elastic Band 최적화
def resample_closed(p, ds):
    """닫힌 고리 경로를 간격 ds로 균일하게 다시 찍기"""
    q = np.vstack([p, p[:1]])
    seg = np.hypot(*np.diff(q, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(8, int(s[-1] / ds))
    t = np.linspace(0.0, s[-1], n, endpoint=False)
    return np.column_stack([np.interp(t, s, q[:, 0]), np.interp(t, s, q[:, 1])])


def elastic_band(path, dist_m, res, ox, oy,
                 iters=300, alpha=0.25, beta=0.04, rho0=0.45, min_clear=0.15, ds=0.1):
    """
    path : 초기 경로 (닫힌 고리로 취급)
    alpha: 내부 힘(수축력) 세기     - 클수록 짧고 부드러워짐
    beta : 외부 힘(반발력) 세기     - 클수록 벽에서 멀어짐
    rho0 : 벽이 밀어내기 시작하는 거리 [m]
    min_clear: 벽과 최소 거리 [m]
    """
    h, w = dist_m.shape
    gr, gc = np.gradient(dist_m)          # 벽에서 멀어지는 방향 (row=y, col=x)

    def sample(p):
        c = np.clip(((p[:, 0] - ox) / res).astype(int), 0, w - 1)
        r = np.clip(((p[:, 1] - oy) / res).astype(int), 0, h - 1)
        d = dist_m[r, c]
        g = np.column_stack([gc[r, c], gr[r, c]])
        n = np.linalg.norm(g, axis=1, keepdims=True)
        return d, g / np.maximum(n, 1e-9)

    b = resample_closed(path, ds)
    for k in range(iters):
        prev, nxt = np.roll(b, 1, axis=0), np.roll(b, -1, axis=0)
        f_int = alpha * (prev + nxt - 2.0 * b)                 # 수축력
        d, g = sample(b)
        mag = np.clip((rho0 - d) / rho0, 0.0, 1.0)[:, None]
        f_ext = beta * mag * g                                 # 반발력
        b = b + f_int + f_ext
        d, g = sample(b)                                       # 벽에 너무 붙은 점은 밀어내기
        push = np.clip(min_clear - d, 0.0, None)[:, None]
        b = b + push * g
        if k % 20 == 19:
            b = resample_closed(b, ds)                         # 점 간격 다시 고르게
    return b


def open_from_robot(loop, rx, ry, ryaw, cut=0.4):
    """닫힌 고리를 로봇 위치에서 시작해 진행 방향으로 한 바퀴 도는 열린 경로로 변환"""
    i0 = int(np.argmin(np.hypot(loop[:, 0] - rx, loop[:, 1] - ry)))
    p = np.roll(loop, -i0, axis=0)
    t = p[min(3, len(p) - 1)] - p[0]
    if t[0] * math.cos(ryaw) + t[1] * math.sin(ryaw) < 0:     # 방향이 반대면 뒤집기
        p = np.vstack([p[:1], p[:0:-1]])
    seg = np.hypot(*np.diff(p, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    return p[s <= s[-1] + seg.mean() - cut]                   # 끝을 조금 잘라서 출발점 직전에 끝나게


def path_length(p):
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T)))


# ============================================================ ROS 노드
class EBandPlanner(Node):
    def __init__(self):
        super().__init__('eband_planner')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('inflate', 0.12)
        self.declare_parameter('eb_iters', 300)
        self.declare_parameter('eb_alpha', 0.25)
        self.declare_parameter('eb_beta', 0.04)
        self.declare_parameter('eb_rho0', 0.45)
        self.declare_parameter('min_clear', 0.15)
        self.declare_parameter('drive', True)    # false면 경로만 보여주고 주행 안 함

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.init_pub = self.create_publisher(Path, '/initial_path', 1)
        self.eb_pub = self.create_publisher(Path, '/eband_path', 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.follow = ActionClient(self, FollowPath, 'follow_path')

        self.map = None
        self.init_msg = None
        self.eb_msg = None
        self.goal_handle = None
        self.last_fb = 0.0
        self.create_timer(0.5, self.step)
        self.create_timer(1.0, self.republish)
        self.get_logger().info('지도(/map)와 로봇 위치 기다리는 중...')

    def p(self, name):
        return self.get_parameter(name).value

    def on_map(self, msg):
        if self.map is None:
            self.map = msg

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

    def republish(self):
        if self.init_msg is not None:
            self.init_pub.publish(self.init_msg)
            self.eb_pub.publish(self.eb_msg)

    def step(self):
        if self.eb_msg is not None or self.map is None:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose
        m = self.map
        h, w, res = m.info.height, m.info.width, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        data = np.array(m.data, dtype=np.int16).reshape(h, w)
        free = (data >= 0) & (data < 25)

        self.get_logger().info(f'로봇 위치 ({rx:.2f}, {ry:.2f}), 경로 계산 시작')
        dist_m = wall_distance(free) * res
        try:
            init = initial_loop(free, dist_m, res, ox, oy, rx, ry, ryaw, inflate=self.p('inflate'))
        except RuntimeError as e:
            self.get_logger().error(str(e))
            self.eb_msg = Path()
            return
        loop = elastic_band(init, dist_m, res, ox, oy,
                            iters=self.p('eb_iters'), alpha=self.p('eb_alpha'),
                            beta=self.p('eb_beta'), rho0=self.p('eb_rho0'),
                            min_clear=self.p('min_clear'))
        eb = open_from_robot(loop, rx, ry, ryaw)
        self.get_logger().info(f'초기 경로(A*) {path_length(init):.2f} m -> '
                               f'Elastic Band 최적화 경로 {path_length(eb):.2f} m')

        self.init_msg = self.to_path_msg(init.tolist())
        self.eb_msg = self.to_path_msg(eb.tolist())
        self.republish()

        # 경로를 CSV 파일로 저장 (x, y 좌표, map 기준 [m])
        np.savetxt('initial_path.csv', init, delimiter=',', header='x,y', comments='', fmt='%.4f')
        np.savetxt('eband_path.csv', eb, delimiter=',', header='x,y', comments='', fmt='%.4f')
        self.get_logger().info('경로 저장: initial_path.csv, eband_path.csv')

        if not self.p('drive'):
            self.get_logger().info('drive:=false -> 경로만 표시합니다')
            return
        if not self.follow.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('follow_path 액션 서버 없음 (Nav2 켜져 있나요?)')
            return
        goal = FollowPath.Goal()
        goal.path = self.eb_msg
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.follow.send_goal_async(goal, feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_accept)
        self.get_logger().info('Nav2 controller에 경로 전달, 주행 시작!')

    def on_accept(self, fut):
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            self.get_logger().error('controller가 경로를 거부함')
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, fb):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_fb > 3.0:
            self.last_fb = now
            self.get_logger().info(f'남은 거리 {fb.feedback.distance_to_goal:.2f} m, '
                                   f'속도 {fb.feedback.speed:.2f} m/s')

    def on_result(self, fut):
        status = fut.result().status
        if status == 4:
            self.get_logger().info('완주! (SUCCEEDED)')
        else:
            self.get_logger().warn(f'주행 종료 (status={status})')
        self.stop()

    def stop(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = EBandPlanner()
    # Gazebo 시뮬레이션 시간 사용 (Nav2와 시간 맞추기)
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
