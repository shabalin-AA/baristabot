"""Управление периферией: гриппер и свободные тела симулятора.

Ответственность модуля:
  * `GripperClient` — реальное управление пальцами через
    `control_msgs/action/FollowJointTrajectory` (не мок);
  * `MuJoCoFreeJointClient` — запись позы свободного тела MuJoCo сервисом
    `set_free_joint_state`. Нужен только в симуляции: в демо-сцене стакан —
    free body без плагина физического захвата, и `attach` в PlanningScene
    переносит его только в модели MoveIt.

⚠️ Для реального робота `MuJoCoFreeJointClient` не нужен: объект удерживается
физически, а сервис `set_free_joint_state` отсутствует. Это включается
флагом `place.teleport: false` в `config/grasp_params.yaml`.
"""

from __future__ import annotations

import time
from typing import Optional, Sequence

from .config_loader import GraspParams


class GripperClient:
    """Управление гриппером через `control_msgs/action/FollowJointTrajectory`."""

    def __init__(self, node, params: GraspParams, callback_group=None):
        """Создать клиента гриппера.

        Args:
            node: ROS 2 нода.
            params: конфигурация пайплайна (секция `gripper`).
            callback_group: группа коллбэков для ActionClient.
        """
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.callback_groups import ReentrantCallbackGroup
        from trajectory_msgs.msg import JointTrajectoryPoint

        self._node = node
        self._params = params.gripper
        group = callback_group or ReentrantCallbackGroup()
        self._client = ActionClient(
            node, FollowJointTrajectory, self._params.action, callback_group=group
        )
        self._duration = Duration
        self._point_msg = JointTrajectoryPoint
        self._goal_type = FollowJointTrajectory

    @property
    def ready(self) -> bool:
        """Доступен ли action-сервер гриппера."""
        return self._client.wait_for_server(
            timeout_sec=self._params.server_timeout_sec
        )

    def set(self, position: float, duration: Optional[float] = None) -> bool:
        """Двигать пальцы в значение `position` (радианы) и дождаться конца.

        Args:
            position: целевой угол сустава пальцев в радианах.
            duration: длительность движения (по умолчанию `gripper.duration_sec`).

        Returns:
            `True`, если цель принята и исполнена.
        """
        if not self.ready:
            return False
        duration = duration if duration is not None else self._params.duration_sec

        goal = self._goal_type.Goal()
        goal.trajectory.joint_names = [self._params.joint]
        point = self._point_msg()
        point.positions = [float(position)]
        point.time_from_start = self._duration(
            sec=int(duration), nanosec=int((duration % 1) * 1e9)
        )
        goal.trajectory.points = [point]

        send_future = self._client.send_goal_async(goal)
        while not send_future.done():
            time.sleep(0.05)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        while not result_future.done():
            time.sleep(0.05)
        return True

    def open(self) -> bool:
        """Полностью открыть гриппер (пресет `gripper.open`)."""
        return self.set(self._params.open)

    def close(self, preset: Optional[float] = None) -> bool:
        """Сжать гриппер.

        Args:
            preset: значение сустава; по умолчанию `gripper.cup_closed`.
        """
        return self.set(
            preset if preset is not None else self._params.cup_closed
        )


class MuJoCoFreeJointClient:
    """Телепортация свободных тел MuJoCo (`set_free_joint_state`).

    В демо-сцене стакан — free body без плагина физического захвата:
    `attach` в PlanningScene переносит его только в модели MoveIt, поэтому
    постановка на место выполняется явной записью qpos симулятора.
    """

    def __init__(self, node, params: GraspParams):
        """Создать клиент свободных тел (создаётся лениво)."""
        self._node = node
        self._params = params.place
        self._client = None
        self._service_type = None

    @property
    def ready(self) -> bool:
        """Доступен ли сервис `set_free_joint_state`."""
        return self._client is not None and self._client.wait_for_service(
            timeout_sec=self._params.server_timeout_sec
        )

    def set_pose(
        self,
        body: str,
        position: Sequence[float],
        frame: Optional[str] = None,
    ) -> bool:
        """Записать позу свободного тела; True при успешном ответе сервиса.

        Args:
            body: имя свободного тела (например `cup`).
            position: `[x, y, z]` в `frame`.
            frame: фрейм записи (по умолчанию `place.frame`, обычно world).

        Returns:
            `True`, если сервис ответил успехом.
        """
        if self._client is None:
            from mujoco_ros2_control_msgs.srv import SetFreeJointState

            self._service_type = SetFreeJointState
            self._client = self._node.create_client(
                SetFreeJointState, self._params.service
            )
        if not self.ready:
            return False

        from mujoco_ros2_control_msgs.msg import FreeJointState

        request = self._service_type.Request()
        entry = FreeJointState()
        entry.name = body
        entry.pose.header.frame_id = frame or self._params.frame
        entry.pose.pose.position.x = float(position[0])
        entry.pose.pose.position.y = float(position[1])
        entry.pose.pose.position.z = float(position[2])
        entry.pose.pose.orientation.w = 1.0
        request.free_joints.append(entry)

        future = self._client.call_async(request)
        deadline = time.monotonic() + self._params.server_timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return False
        response = future.result()
        return bool(getattr(response, "success", False))