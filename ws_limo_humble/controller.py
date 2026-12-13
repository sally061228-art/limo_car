#!/usr/bin/env python3
"""
controller.py  -  Controller만 따로 실행하는 파일

실행: python3 controller.py   (ws_limo_humble 폴더에서)

[하는 일]
 1) Nav2 controller_server를 켠다 (nav2_params.yaml 사용, Regulated Pure Pursuit).
 2) configure → activate 순서로 시동을 건다 (원래 ros2 lifecycle set 두 줄로 하던 것).
 3) 그 뒤에는 경로(follow_path)를 기다린다.
    global_planner.py나 local_planner.py가 경로를 보내면 그 경로를 따라간다.
끄기: Ctrl+C
"""
import os
import signal
import subprocess

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition

PARAMS = os.path.abspath('nav2_params.yaml')


def main():
    if not os.path.exists(PARAMS):
        print('[CONTROLLER] nav2_params.yaml이 없습니다. ws_limo_humble 폴더에서 실행하세요.')
        return

    # 1) controller_server 켜기
    proc = subprocess.Popen(['ros2', 'run', 'nav2_controller', 'controller_server',
                             '--ros-args', '--params-file', PARAMS, '-p', 'use_sim_time:=true',
                             '-r', 'cmd_vel:=cmd_vel_nav'])  # 속도는 safety_gate.py를 거쳐 /cmd_vel로 나감
    rclpy.init()
    node = Node('controller_starter')
    log = node.get_logger()
    try:
        cli = node.create_client(ChangeState, '/controller_server/change_state')
        log.info('[CONTROLLER] controller_server 켜는 중...')
        while not cli.wait_for_service(timeout_sec=1.0):
            if proc.poll() is not None:
                log.error('[CONTROLLER] controller_server가 꺼졌습니다. 위 에러를 확인하세요.')
                return

        # 2) 시동: configure → activate
        for tid, name in ((Transition.TRANSITION_CONFIGURE, 'configure'),
                          (Transition.TRANSITION_ACTIVATE, 'activate')):
            req = ChangeState.Request()
            req.transition.id = tid
            log.info(f'[CONTROLLER] {name} ...')
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut)
            res = fut.result()
            if res is None or not res.success:
                log.error(f'[CONTROLLER] {name} 실패 - Localization(T2)이 켜져 있는지 확인하세요.')
                return
            log.info(f'[CONTROLLER] {name} 성공')

        log.info('[CONTROLLER] 준비 완료: Regulated Pure Pursuit 컨트롤러 활성화. 경로를 기다리는 중 (끄기: Ctrl+C)')
        node.destroy_node()
        node = None
        rclpy.shutdown()

        # 3) controller_server가 켜져 있는 동안 기다림
        proc.wait()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except (subprocess.TimeoutExpired, KeyboardInterrupt):
                proc.kill()


if __name__ == '__main__':
    main()
