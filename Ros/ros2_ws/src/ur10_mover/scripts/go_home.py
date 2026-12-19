#!/usr/bin/env python3
"""FR3'ü home pozuna götürür:  ros2 run ur10_mover go_home.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient

import fr3_common as fr3


def main():
    rclpy.init()
    node = rclpy.create_node('go_home')
    scale = node.declare_parameter('velocity_scale', 0.1).value
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=15.0):
        print('MoveIt bulunamadı. Önce robotu başlatın (moveit.launch.py).')
        return 1
    goal = MoveGroup.Goal()
    r = goal.request
    r.group_name = fr3.GROUP_NAME
    r.num_planning_attempts = 5
    r.allowed_planning_time = 5.0
    r.max_velocity_scaling_factor = scale
    r.max_acceleration_scaling_factor = scale
    r.start_state.is_diff = True
    r.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=n, position=q, tolerance_above=1e-3,
                        tolerance_below=1e-3, weight=1.0)
        for n, q in zip(fr3.JOINT_NAMES, fr3.HOME_POSE)])]
    print('Home pozuna gidiliyor...')
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    handle = future.result()
    if handle is None or not handle.accepted:
        print('İstek kabul edilmedi.')
        return 1
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result, timeout_sec=120.0)
    except KeyboardInterrupt:
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)
        print('İptal edildi.')
        return 1
    if not result.done() or result.result().result.error_code.val != MoveItErrorCodes.SUCCESS:
        print('Home pozuna gidilemedi, MoveIt terminaline bakın.')
        return 1
    print('Home pozunda.')
    return 0


if __name__ == '__main__':
    code = main()
    rclpy.try_shutdown()
    sys.exit(code)
