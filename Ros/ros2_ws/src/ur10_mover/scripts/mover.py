#!/usr/bin/env python3
"""
RAMPA hareket sunucusu: Franka Research 3, ROS 2 Jazzy, MoveIt 2.

Unity'nin beklediği servisler ROS 1 sürümüyle aynı:
  planner, get_joint_state, execute, discard, gripper
"execute" hemen "started" döner; sonuç /rampa/execution_status konusunda yayınlanır.

Robota yalnızca MoveIt üzerinden konuşur. Sahte ve gerçek robotta aynı kod çalışır.
"""
import os
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import numpy as np
import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetStateValidity
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from ur10_mover.srv import (DiscardService, ExecutionService, GripperService, PlannerService,
                            StateService)

import fr3_common as fr3


class MoverError(Exception):
    """Kullanıcıya gösterilecek hata."""


class Mover(Node):
    def __init__(self):
        super().__init__('ur10_mover_server')
        p = self.declare_parameter
        # İlk gerçek robot denemelerinde 0.1'in üstüne çıkmayın.
        self.velocity_scale = p('velocity_scale', 0.1).value
        self.acceleration_scale = p('acceleration_scale', 0.1).value
        self.eef_step = p('cartesian_eef_step', 0.01).value
        # Yolun en az bu kadarı planlanamazsa istek reddedilir.
        self.min_fraction = p('min_fraction', 0.99).value
        # Canlı el takibi: yalnızca ekrandaki robotu hareket ettirir.
        self.min_fraction_realtime = p('min_fraction_realtime', 0.3).value
        # Bir adımda izin verilen en büyük eklem sıçraması (dirsek dönmesini engeller).
        self.max_joint_jump = p('max_joint_jump', 0.5).value
        # Unity "aşağı" yönü home pozundaki elden 180 derece dönük geliyor. Franka Hand
        # simetrik olduğu için hedefi kendi ekseninde çevirip gereksiz dönüşü önlüyoruz.
        self.flip_tool = p('flip_tool_180', True).value
        # Franka Hand: parmak başına metre (0 = kapalı, 0.04 = tam açık).
        self.gripper_open = p('gripper_open', 0.039).value
        self.gripper_close = p('gripper_close', 0.0).value
        self.gripper_force = p('gripper_force', 20.0).value
        self.trajectory_file = os.path.expanduser(
            p('trajectory_file', '~/.ros/rampa_trajectory.npy').value)

        self.joints = {}
        self.joints_lock = threading.Lock()
        self.executing = threading.Lock()

        clients = ReentrantCallbackGroup()
        self.cartesian = self.create_client(
            GetCartesianPath, '/compute_cartesian_path', callback_group=clients)
        self.validity = self.create_client(
            GetStateValidity, '/check_state_validity', callback_group=clients)
        self.move_group = ActionClient(self, MoveGroup, '/move_action', callback_group=clients)
        self.execute_client = ActionClient(
            self, ExecuteTrajectory, '/execute_trajectory', callback_group=clients)
        self.gripper = ActionClient(
            self, GripperCommand, '/franka_gripper/gripper_action', callback_group=clients)
        self.create_subscription(
            JointState, '/joint_states', self.on_joint_state, 10, callback_group=clients)
        self.status = self.create_publisher(String, '/rampa/execution_status', 10)

        # Planlar sırayla, diğerleri planlama sürerken de yanıtlanır.
        self.create_service(PlannerService, 'planner', self.on_plan,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(StateService, 'get_joint_state', self.on_get_state,
                            callback_group=clients)
        self.create_service(ExecutionService, 'execute', self.on_execute, callback_group=clients)
        self.create_service(DiscardService, 'discard', self.on_discard, callback_group=clients)
        self.create_service(GripperService, 'gripper', self.on_gripper,
                            callback_group=MutuallyExclusiveCallbackGroup())

        self.ready_timer = self.create_timer(1.0, self.check_ready, callback_group=clients)
        self.get_logger().info('MoveIt ve robot bekleniyor...')

    # ------------------------------------------------------------------ yardımcılar
    def check_ready(self):
        if (self.cartesian.service_is_ready() and self.validity.service_is_ready()
                and self.move_group.server_is_ready() and self.execute_client.server_is_ready()
                and self.current_joints() is not None):
            self.ready_timer.cancel()
            self.get_logger().info('HAZIR: Unity istekleri kabul ediliyor.')
            if not self.gripper.server_is_ready():
                self.get_logger().warning(
                    'Gripper sunucusu yok (sahte robotta normal). Gripper komutları atlanacak.')

    def on_joint_state(self, msg):
        with self.joints_lock:
            self.joints.update(zip(msg.name, msg.position))

    def current_joints(self):
        with self.joints_lock:
            if any(n not in self.joints for n in fr3.JOINT_NAMES):
                return None
            return [self.joints[n] for n in fr3.JOINT_NAMES]

    def wait(self, future, timeout, what):
        """Executor başka thread'lerde döndüğü için future burada beklenebilir."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise MoverError(f'{what}: {timeout:.0f} saniyede yanıt gelmedi')
        return future.result()

    @staticmethod
    def robot_state(joints):
        state = RobotState()
        state.joint_state.name = list(fr3.JOINT_NAMES)
        state.joint_state.position = [float(j) for j in joints]
        state.is_diff = True  # parmaklar gibi diğer eklemler şu anki halinde kalsın
        return state

    def run_action(self, client, goal, timeout, what):
        if not client.server_is_ready():
            raise MoverError(f'{what}: MoveIt hazır değil')
        handle = self.wait(client.send_goal_async(goal), 10.0, what)
        if not handle.accepted:
            raise MoverError(f'{what}: istek reddedildi')
        try:
            return self.wait(handle.get_result_async(), timeout, what).result
        except MoverError:
            handle.cancel_goal_async()  # süre dolduysa kolu durdur
            raise

    # ------------------------------------------------------------------ planlama
    def target_pose(self, pose):
        q = np.array([pose.orientation.x, pose.orientation.y,
                      pose.orientation.z, pose.orientation.w])
        norm = np.linalg.norm(q)
        if not np.isfinite(norm) or norm < 1e-6:
            raise MoverError('hedefin yönü (quaternion) geçersiz')
        q = q / norm
        if self.flip_tool:
            q = fr3.quat_multiply(q, (0.0, 0.0, 1.0, 0.0))
        out = Pose()
        out.position = pose.position
        (out.orientation.x, out.orientation.y,
         out.orientation.z, out.orientation.w) = (float(v) for v in q)
        return out

    def plan_segment(self, start, pose, min_fraction):
        req = GetCartesianPath.Request()
        req.header.frame_id = fr3.BASE_LINK
        req.header.stamp = self.get_clock().now().to_msg()
        req.start_state = self.robot_state(start)
        req.group_name = fr3.GROUP_NAME
        req.link_name = fr3.EE_LINK
        req.waypoints = [self.target_pose(pose)]
        req.max_step = self.eef_step
        req.revolute_jump_threshold = self.max_joint_jump
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = self.velocity_scale
        req.max_acceleration_scaling_factor = self.acceleration_scale
        res = self.wait(self.cartesian.call_async(req), 10.0, 'Planlama')
        if not res.solution.joint_trajectory.points or res.fraction < min_fraction:
            p = pose.position
            raise MoverError(
                f'yolun yalnızca %{max(res.fraction, 0) * 100:.0f} kadarı planlanabildi, '
                f'hedef ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m: erişim dışında, çarpışmalı '
                f'veya eklem limitinde olabilir')
        return res.solution

    def on_plan(self, req, res):
        res.request_type = req.request_type
        res.pose_list = req.pose_list
        realtime = req.request_type == 'realTime'
        try:
            if not self.cartesian.service_is_ready():
                raise MoverError('MoveIt hazır değil')
            if not req.pose_list:
                raise MoverError('istekte hiç nokta yok')
            start, problem = fr3.normalize_joints(req.joints_input)
            if problem:
                start = self.current_joints()
                if start is None:
                    raise MoverError('robotun eklem açıları henüz gelmedi')
                self.get_logger().warning(
                    f'Unity başlangıç pozu kullanılamadı ({problem}); robotun şu anki '
                    'pozundan başlanıyor.')
            fraction = self.min_fraction_realtime if realtime else self.min_fraction
            for i, pose in enumerate(req.pose_list):
                try:
                    solution = self.plan_segment(start, pose, fraction)
                except MoverError as e:
                    raise MoverError(f'{i + 1}/{len(req.pose_list)}. nokta: {e}') from e
                start = list(solution.joint_trajectory.points[-1].positions)
                res.trajectories.append(solution)
            if not realtime:
                self.save(res.trajectories)
                self.get_logger().info(f'{len(req.pose_list)} nokta planlandı.')
        except MoverError as e:
            self.get_logger().error(f'Planlama başarısız: {e}')
            res.trajectories = []
            res.output_msg = 'Timeout'  # Unity başarısızlığı bu kelimeyle tanıyor
        return res

    def save(self, trajectories):
        points = [list(p.positions) for t in trajectories for p in t.joint_trajectory.points]
        try:
            os.makedirs(os.path.dirname(self.trajectory_file) or '.', exist_ok=True)
            np.save(self.trajectory_file, np.array(points))
        except OSError as e:
            self.get_logger().warning(f'Yörünge kaydedilemedi: {e}')

    def on_discard(self, _req, res):
        try:
            os.remove(self.trajectory_file)
        except FileNotFoundError:
            pass
        res.output_msg = 'success'
        return res

    def on_get_state(self, _req, res):
        joints = self.current_joints()
        if joints is None:
            res.output_msg = 'Robotun eklem açıları henüz gelmedi'
            return res
        res.output_msg = 'success'
        res.current_joint_angles = [float(j) for j in joints]
        return res

    # ------------------------------------------------------------------ çalıştırma
    def on_execute(self, req, res):
        points = []
        for i, item in enumerate(req.joint_states):
            q, problem = fr3.normalize_joints(item.list)
            if problem:
                res.output_msg = f'Error: {i + 1}. nokta: {problem}'
                self.get_logger().error(res.output_msg)
                return res
            points.append(q)
        if not points:
            res.output_msg = 'Error: empty trajectory'
            return res
        if not self.executing.acquire(blocking=False):
            res.output_msg = 'Error: execution already in progress'
            return res
        threading.Thread(target=self.run_execution, args=(points,), daemon=True).start()
        res.output_msg = 'started'
        return res

    def run_execution(self, points):
        try:
            # Kol hiç oynamadan önce zamanlama ve çarpışma kontrolü biter.
            timed = None
            if len(fr3.remove_duplicates(points)) > 1:
                timed = fr3.time_parameterize(
                    points, self.velocity_scale, self.acceleration_scale)
                self.check_collisions(timed[1])
            self.get_logger().info(f'{len(points)} nokta: başlangıca gidiliyor...')
            self.move_to(points[0])
            if timed is not None:
                self.get_logger().info(f'Çizim uygulanıyor ({timed[0][-1]:.1f} saniye)...')
                self.follow(*timed)
            self.get_logger().info('Yörünge tamamlandı.')
            self.status.publish(String(data='success'))
        except (MoverError, ValueError) as e:
            self.get_logger().error(f'Çalıştırma durduruldu: {e}')
            self.status.publish(String(data=f'failed: {e}'))
        except Exception as e:  # thread sessizce ölmesin
            self.get_logger().error(f'Beklenmeyen hata: {e!r}')
            self.status.publish(String(data=f'failed: {e!r}'))
        finally:
            self.executing.release()

    def check_collisions(self, positions):
        last = None
        for i, q in enumerate(positions):
            is_end = i == len(positions) - 1
            if last is not None and not is_end and np.max(np.abs(q - last)) < 0.03:
                continue
            last = q
            req = GetStateValidity.Request()
            req.robot_state = self.robot_state(q)
            req.group_name = fr3.GROUP_NAME
            if not self.wait(self.validity.call_async(req), 5.0, 'Çarpışma kontrolü').valid:
                raise MoverError('yörünge çarpışmalı veya geçersiz bir pozdan geçiyor')

    def move_to(self, joints):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = fr3.GROUP_NAME
        r.num_planning_attempts = 5
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = self.velocity_scale
        r.max_acceleration_scaling_factor = self.acceleration_scale
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(q), tolerance_above=1e-3,
                            tolerance_below=1e-3, weight=1.0)
            for n, q in zip(fr3.JOINT_NAMES, joints)])]
        result = self.run_action(self.move_group, goal, 120.0, 'Başlangıca gitme')
        self.check_result(result.error_code, 'Başlangıca gitme')
        self.check_arrived(joints, 'Başlangıca gitme')

    def follow(self, time, pos, vel, acc):
        goal = ExecuteTrajectory.Goal()
        traj = goal.trajectory.joint_trajectory
        traj.joint_names = list(fr3.JOINT_NAMES)
        for t, q, v, a in zip(time, pos, vel, acc):
            point = JointTrajectoryPoint()
            point.positions = q.tolist()
            point.velocities = v.tolist()
            point.accelerations = a.tolist()
            point.time_from_start = Duration(seconds=float(t)).to_msg()
            traj.points.append(point)
        result = self.run_action(
            self.execute_client, goal, float(time[-1]) * 2.0 + 15.0, 'Çizimi uygulama')
        self.check_result(result.error_code, 'Çizimi uygulama')
        self.check_arrived(pos[-1], 'Çizimi uygulama')

    def check_result(self, code, what):
        if code.val != MoveItErrorCodes.SUCCESS:
            raise MoverError(f'{what}: MoveIt hata kodu {code.val}')

    def check_arrived(self, target, what, tolerance=0.02, timeout=3.0):
        """MoveIt "başarılı" dese de kolun gerçekten oraya gittiğini doğrula."""
        clock = self.get_clock()
        end = clock.now() + Duration(seconds=timeout)
        error = None
        while clock.now() < end:
            error = float(np.max(np.abs(np.array(self.current_joints()) - np.array(target))))
            if error < tolerance:
                return
            threading.Event().wait(0.05)
        raise MoverError(
            f'{what}: kol hedefe ulaşmadı (fark {error:.2f} rad). Sahte robotta '
            "fr3_ros_controllers.yaml içindeki command_interfaces 'position' olmalı")

    # ------------------------------------------------------------------ gripper
    def on_gripper(self, req, res):
        widths = {'open': self.gripper_open, 'close': self.gripper_close}
        if req.input_msg not in widths:
            res.output_msg = f'Unknown command: {req.input_msg}'
            return res
        if not self.gripper.server_is_ready():
            res.output_msg = 'Gripper not available (simulation)'
            self.get_logger().warning(f"Gripper '{req.input_msg}' atlandı: sunucu yok.")
            return res
        goal = GripperCommand.Goal()
        goal.command.position = float(widths[req.input_msg])
        goal.command.max_effort = float(self.gripper_force)
        try:
            handle = self.wait(self.gripper.send_goal_async(goal), 3.0, 'Gripper')
            if not handle.accepted:
                raise MoverError('gripper isteği reddetti')
            self.wait(handle.get_result_async(), 5.0, 'Gripper')
            res.output_msg = 'success'
        except MoverError as e:
            self.get_logger().error(str(e))
            res.output_msg = f'Failed: {e}'
        return res


def main():
    rclpy.init()
    node = Mover()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
