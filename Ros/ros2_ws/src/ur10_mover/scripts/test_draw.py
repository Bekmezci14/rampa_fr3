#!/usr/bin/env python3
"""
Unity olmadan deneme: kola havada bir kare çizdirir.
  ros2 run ur10_mover test_draw.py             # yalnızca planla
  ros2 run ur10_mover test_draw.py --execute   # planla ve kolu oynat
Unity'nin yaptığını taklit eder: önce "planner", sonra "execute" servisini çağırır.
"""
import sys

import rclpy
from geometry_msgs.msg import Pose
from std_msgs.msg import String

from ur10_mover.msg import ListOfFloats
from ur10_mover.srv import ExecutionService, PlannerService, StateService


def call(node, kind, name, request, timeout):
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=10.0):
        sys.exit(f"'{name}' servisi yok. mover.py çalışıyor mu?")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        sys.exit(f"'{name}' yanıt vermedi.")
    return future.result()


def main():
    rclpy.init()
    node = rclpy.create_node('test_draw')
    status = []
    node.create_subscription(String, '/rampa/execution_status',
                             lambda m: status.append(m.data), 10)
    state = call(node, StateService, 'get_joint_state', StateService.Request(), 10.0)
    if state.output_msg != 'success':
        sys.exit(state.output_msg)

    request = PlannerService.Request(request_type='poses', input_msg='down')
    request.joints_input = state.current_joint_angles
    # Robotun 40-55 cm önünde, 45 cm yükseklikte 15-20 cm'lik bir kare.
    for x, y in [(0.40, -0.10), (0.55, -0.10), (0.55, 0.10), (0.40, 0.10), (0.40, -0.10)]:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, 0.45
        # Unity'deki Quaternion.Euler(180, 0, 0)'ın ROS karşılığı: el aşağı bakar.
        pose.orientation.y = 1.0
        pose.orientation.w = 0.0
        request.pose_list.append(pose)
    plan = call(node, PlannerService, 'planner', request, 60.0)
    if plan.output_msg:
        sys.exit('Plan başarısız, mover.py terminaline bakın.')
    print(f'Plan tamam: {len(plan.trajectories)} parça.')
    if '--execute' not in sys.argv:
        print('Kolu oynatmak için --execute ekleyin.')
        return

    run = ExecutionService.Request()
    for t in plan.trajectories:
        for p in t.joint_trajectory.points:
            run.joint_states.append(ListOfFloats(list=p.positions))
    answer = call(node, ExecutionService, 'execute', run, 10.0)
    print(f'execute: {answer.output_msg}')
    if answer.output_msg != 'started':
        sys.exit(1)
    while rclpy.ok() and not status:
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Sonuç: {status[0]}')
    if status[0] != 'success':
        sys.exit(1)


if __name__ == '__main__':
    main()
