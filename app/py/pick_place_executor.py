"""Модуль В: контроллер выполнения захвата и обработки ошибок.

Выполняет проверенный генератором план захвата и возвращает структурированный
результат каждого шага, чтобы внешний оркестратор (или цикл обратной связи от
CV-ноды) мог повторно вызвать `pick_object` с обновлёнными координатами.

Последовательность захвата:
  1. открыть гриппер;
  2. `pre_grasp` обычным планировщиком с учётом коллизий;
  3. линейный наезд на объект (`grasp`) с отключённой проверкой коллизий —
     иначе MoveIt прервёт траекторию, когда пальцы начнут обхватывать цилиндр;
  4. прикрепить объект в `PlanningScene` и сжать гриппер;
  5. линейный подъём (`lift`) с учётом коллизий.

MoveIt Task Constructor не используется: только `pymoveit2`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Sequence

from grasp_config import GraspParams
from grasp_generator import (
    GRASP,
    LIFT,
    PLACE,
    PLACE_PRE,
    PRE_GRASP,
    GraspCandidate,
    GraspGenerator,
    ObjectSpec,
)
from scene_manager import SceneManager

# Коды ошибок moveit_msgs/msg/MoveItErrorCode (Humble).
IK_FAILED_CODE = -31  # NO_IK_SOLUTION
COLLISION_CODES = (
    -10,  # START_STATE_IN_COLLISION
    -11,  # START_STATE_VIOLATES_PATH_CONSTRAINTS
    -12,  # GOAL_IN_COLLISION
    -13,  # GOAL_VIOLATES_PATH_CONSTRAINTS
)
TIMED_OUT_CODE = -6


class Status(str, Enum):
    """Структурированный статус выполнения шага."""

    SUCCESS = "SUCCESS"
    IK_FAILED = "IK_FAILED"
    PLANNING_FAILED = "PLANNING_FAILED"
    EXECUTION_FAILED = "EXECUTION_FAILED"
    GRIPPER_FAILED = "GRIPPER_FAILED"
    NO_CANDIDATE = "NO_CANDIDATE"


@dataclass
class Result:
    """Результат выполнения `pick_object` (или отдельного шага)."""

    status: Status = Status.SUCCESS
    message: str = ""
    error_code: Optional[int] = None
    candidate: Optional[GraspCandidate] = None
    steps: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return self.status is Status.SUCCESS

    def add(self, step: str) -> None:
        self.steps.append(step)

    def fail(
        self,
        status: Status,
        message: str,
        error_code: Optional[int] = None,
    ) -> "Result":
        self.status = status
        self.message = message
        self.error_code = error_code
        return self


class GripperClient:
    """Управление гриппером через `control_msgs/action/FollowJointTrajectory`."""

    def __init__(self, node, params: GraspParams, callback_group=None):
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
        return self._client.wait_for_server(
            timeout_sec=self._params.server_timeout_sec
        )

    def set(self, position: float, duration: Optional[float] = None) -> bool:
        """Двигать пальцы в значение `position` (радианы) и дождаться конца."""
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


class MuJoCoFreeJointClient:
    """Телепортация свободных тел MuJoCo (`set_free_joint_state`).

    В демо-сцене стакан — free body без плагина физического захвата:
    `attach` в PlanningScene переносит его только в модели MoveIt, поэтому
    постановка на место выполняется явной записью qpos симулятора.
    """

    def __init__(self, node, params: GraspParams):
        self._node = node
        self._params = params.place
        self._client = None
        self._service_type = None

    @property
    def ready(self) -> bool:
        return self._client is not None and self._client.wait_for_service(
            timeout_sec=self._params.server_timeout_sec
        )

    def set_pose(
        self,
        body: str,
        position: Sequence[float],
        frame: Optional[str] = None,
    ) -> bool:
        """Записать позу свободного тела; True при успешном ответе сервиса."""
        if self._client is None:
            from mujoco_ros2_control_msgs.srv import (  # noqa: WPS433
                SetFreeJointState,
            )

            self._service_type = SetFreeJointState
            self._client = self._node.create_client(
                SetFreeJointState, self._params.service
            )
        if not self.ready:
            return False

        from mujoco_ros2_control_msgs.msg import FreeJointState  # noqa: WPS433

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


class PickPlaceExecutor:
    """Выполняет захват объекта по плану генератора поз."""

    def __init__(
        self,
        moveit,
        scene: SceneManager,
        generator: GraspGenerator,
        gripper: GripperClient,
        params: GraspParams,
        node=None,
    ):
        self._moveit = moveit
        self._scene = scene
        self._generator = generator
        self._gripper = gripper
        self._params = params
        self._active_object_id: Optional[str] = None
        # Клиент свободных тел MuJoCo: нужен для постановки объекта в целевую
        # точку (attach переносит тело только в модели MoveIt).
        self._free_joints: Optional[MuJoCoFreeJointClient] = MuJoCoFreeJointClient(
            node, params
        )
        # Последний успешно выполненного захвата кандидат и объект: они нужны
        # постановке, которая продолжает ту же кинематическую цепочку.
        self._last_candidate: Optional[GraspCandidate] = None
        self._last_object: Optional[ObjectSpec] = None

    # ------------------------------------------------------------------
    # Высокоуровневая точка входа
    # ------------------------------------------------------------------

    def pick_object(
        self,
        object_spec: ObjectSpec,
        place_target: Optional[Sequence[float]] = None,
    ) -> Result:
        """Захватить объект и поднять его над столом.

        Возвращает структурированный `Result`; при сбое внешний оркестратор
        может поправить координаты в `object_spec` и вызвать метод повторно.
        """
        result = Result()

        candidates = self._generator.generate(object_spec, place_target)
        candidate = self._generator.best(candidates)
        result.candidate = candidate

        if candidate is None:
            # Ни один кандидат не достижим: сначала проверяем, работает ли
            # IK-путь вообще, иначе координаты точек ни о чём не говорят.
            self._generator.self_test()
            nearest = min(candidates, key=lambda item: abs(item.delta_deg))
            print(self._generator.describe(nearest))
            return result.fail(
                Status.NO_CANDIDATE,
                "Ни один кандидат не прошёл проверку IK",
                error_code=IK_FAILED_CODE,
            )

        self._report_candidate(candidates, candidate)

        try:
            # Шаг 1: открыть гриппер.
            if not self._gripper.set(self._params.gripper.open):
                return result.fail(
                    Status.GRIPPER_FAILED, "Не удалось открыть гриппер"
                )
            result.add("gripper:open")

            # Шаг 2: подход к объекту с учётом коллизий.
            if not self._move(candidate.waypoint(PRE_GRASP), cartesian=False):
                return self._classify_move_failure(result, "pre_grasp")

            # Шаг 3: линейный наезд на объект без проверки коллизий.
            if not self._move(
                candidate.waypoint(GRASP), cartesian=True, avoid_collisions=False
            ):
                return self._classify_move_failure(result, "grasp")

            # Шаг 4: прикрепить объект и сжать гриппер.
            self._scene.attach(object_spec.id)
            self._active_object_id = object_spec.id
            closed = (
                object_spec.closed_gripper
                if object_spec.closed_gripper is not None
                else self._params.gripper.cup_closed
            )
            if not self._gripper.set(closed):
                return result.fail(
                    Status.GRIPPER_FAILED, "Не удалось сжать гриппер"
                )
            result.add("gripper:close")

            # Шаг 5: линейный подъём с учётом коллизий.
            if not self._move(candidate.waypoint(LIFT), cartesian=True):
                return self._classify_move_failure(result, "lift")

            result.add("lift")
            self._last_candidate = candidate
            self._last_object = object_spec
            return result
        finally:
            self._restore_collision_state()

    def release_object(self, obj_id: Optional[str] = None) -> Result:
        """Отпустить объект: открепить в planning scene и открыть гриппер.

        Вызывается после постановки объекта в целевую точку; `obj_id` по
        умолчанию берётся из последнего успешного `pick_object`.
        """
        result = Result()
        target = obj_id or self._active_object_id
        if target is not None:
            self._scene.detach(target)
            self._active_object_id = None
            result.add("detach")
        if not self._gripper.set(self._params.gripper.open):
            return result.fail(Status.GRIPPER_FAILED, "Не удалось открыть гриппер")
        result.add("gripper:open")
        return result

    def place_object(
        self,
        place_target: Optional[Sequence[float]] = None,
        obj_id: Optional[str] = None,
        teleport: Optional[bool] = None,
    ) -> Result:
        """Поставить поднятый объект в целевую точку и отпустить его.

        Цепочка: подход к `place_pre` обычным планировщиком -> линейный спуск
        в `place` без проверки коллизий (пальцы и объект касаются стола) ->
        detach и открытие гриппера -> отход вверх по `place_pre`.

        Точки берёт из последнего захвата: они уже прошли сквозную IK-проверку
        вместе с постановкой. `place_target` переопределяет цель и пересчитывает
        точки по смещению «ee -> объект», запомненному при захвате.

        `teleport` (по умолчанию из `place.teleport`) доставляет объект в
        целевую точку через `set_free_joint_state`: в демо-сцене стакан —
        свободное тело MuJoCo без плагина физического захвата, и attach
        переносит его только в модели MoveIt.
        """
        result = Result()
        candidate = self._last_candidate
        if candidate is None:
            return result.fail(
                Status.PLANNING_FAILED,
                "place_object вызван до успешного pick_object",
            )

        if place_target is not None:
            candidate = self._generator.retarget_place(candidate, place_target)
            if candidate is None:
                return result.fail(
                    Status.NO_CANDIDATE,
                    "Для этой точки постановки нет проходимого кандидата",
                    error_code=IK_FAILED_CODE,
                )
            self._last_candidate = candidate

        for name in (PLACE_PRE, PLACE):
            try:
                candidate.waypoint(name)
            except KeyError:
                return result.fail(
                    Status.PLANNING_FAILED,
                    f"У кандидата нет точки '{name}': захват планировался без place_target",
                )

        target_id = obj_id or self._active_object_id
        try:
            # Шаг 1: над целью, с учётом коллизий.
            if not self._move(candidate.waypoint(PLACE_PRE), cartesian=False):
                return self._classify_move_failure(result, "place_pre")
            result.add("place_pre")

            # Шаг 2: линейный спуск/перенос в точку постановки. Коллизии
            # отключаем: объект и пальцы в конце пути касаются стола.
            if not self._move(
                candidate.waypoint(PLACE), cartesian=True, avoid_collisions=False
            ):
                return self._classify_move_failure(result, "place")
            result.add("place")

            # Шаг 3: открепить и открыть гриппер — объект остаётся на месте.
            release = self.release_object(target_id)
            if not release.ok:
                return result.fail(release.status, release.message, release.error_code)
            result.steps.extend(release.steps)

            # Шаг 4: доставить объект в целевую точку симулятора. Делается
            # после открытия гриппера, чтобы MuJoCo не держал тело в пальцах.
            if teleport is None:
                teleport = self._params.place.teleport
            if teleport and target_id is not None:
                if not self._teleport(target_id, place_target):
                    return result.fail(
                        Status.EXECUTION_FAILED,
                        f"Не удалось доставить '{target_id}' в целевую точку "
                        f"({self._params.place.service})",
                    )
                result.add("teleport")
                time.sleep(self._params.place.settle_sec)
                # Planning scene знает старое место объекта: без этой правки
                # следующий план будет считать стакан там, где его уже нет.
                if place_target is not None:
                    # SceneManager.move трактует координаты как world, а у нас
                    # цель уже в base_link.
                    self._scene.move(
                        target_id, place_target, self._params.robot.base_link
                    )
                    result.add("scene:sync")

            # Шаг 5: отойти, чтобы не задеть поставленный объект.
            if not self._move(candidate.waypoint(PLACE_PRE), cartesian=True):
                return self._classify_move_failure(result, "place_retreat")
            result.add("retreat")
            return result
        finally:
            self._restore_collision_state()

    def _teleport(self, obj_id: str, place_target: Optional[Sequence[float]]) -> bool:
        """Записать позу свободного тела MuJoCo в целевую точку."""
        if self._free_joints is None or place_target is None:
            return False
        world = self._scene.to_world(place_target)
        return self._free_joints.set_pose(obj_id, world)

    def reset_scene_object(self, name: str) -> bool:
        """Вернуть объект сцены в исходную точку из конфига.

        Нужно для повторяемости демо: planning scene при каждом запуске
        получает объект в позиции из `scene`, а симулятор помнит, куда его
        поставил предыдущий прогон.
        """
        if self._free_joints is None:
            return False
        config = self._params.scene[name]
        return self._free_joints.set_pose(config.id, config.position, config.frame)

    def _object_center(self) -> Sequence[float]:
        """Центр последнего объекта в `base_link` (для смещения ee -> объект)."""
        spec = self._last_object
        if spec is None:
            raise RuntimeError("Нет последнего объекта: нечего ставить")
        return spec.center

    # ------------------------------------------------------------------
    # Выполнение шагов
    # ------------------------------------------------------------------

    def _move(self, waypoint, cartesian: bool, avoid_collisions: bool = True) -> bool:
        """Переместить кисть в точку траектории."""
        planning = self._params.planning
        if cartesian:
            self._set_cartesian_avoid_collisions(avoid_collisions)

        moved = bool(
            self._moveit.move_to_pose(
                position=tuple(waypoint.position),
                quat_xyzw=tuple(waypoint.quat_xyzw),
                frame_id=self._params.robot.base_link,
                cartesian=cartesian,
                cartesian_max_step=planning.cartesian_max_step,
                cartesian_fraction_threshold=planning.cartesian_fraction_threshold,
                timeout_sec=planning.timeout_sec,
            )
        )
        if not moved:
            return False
        return bool(
            self._moveit.wait_until_executed(
                timeout_sec=planning.execution_timeout_sec
            )
        )

    def _set_cartesian_avoid_collisions(self, value: bool) -> None:
        """Управлять `avoid_collisions` для линейных участков пути."""
        try:
            self._moveit.cartesian_avoid_collisions = bool(value)
        except AttributeError:
            pass

    def _restore_collision_state(self) -> None:
        """Вернуть проверку коллизий в исходное состояние."""
        self._set_cartesian_avoid_collisions(True)

    def _classify_move_failure(self, result: Result, step: str) -> Result:
        """Определить причину провала движения по коду ошибки MoveIt."""
        code = self._last_error_code()
        message = self._last_failure_message() or f"Сбой шага {step}"
        if code == IK_FAILED_CODE:
            return result.fail(Status.IK_FAILED, f"{step}: {message}", code)
        if code in COLLISION_CODES:
            return result.fail(Status.PLANNING_FAILED, f"{step}: {message}", code)
        if code == TIMED_OUT_CODE:
            return result.fail(Status.EXECUTION_FAILED, f"{step}: {message}", code)
        if code is not None:
            return result.fail(Status.PLANNING_FAILED, f"{step}: {message}", code)
        return result.fail(Status.EXECUTION_FAILED, f"{step}: {message}", code)

    def _last_error_code(self) -> Optional[int]:
        getter = getattr(self._moveit, "get_last_execution_error_code", None)
        if not callable(getter):
            return None
        code = getter()
        if code is None:
            return None
        if hasattr(code, "val"):
            code = code.val
        try:
            return int(code)
        except (TypeError, ValueError):
            return None

    def _last_failure_message(self) -> Optional[str]:
        failure = getattr(self._moveit, "last_failure", None)
        if not callable(failure):
            return None
        try:
            value = failure()
        except Exception:
            return None
        if value is None:
            return None
        text = str(value).strip()
        return text or None

    # ------------------------------------------------------------------
    # Диагностика
    # ------------------------------------------------------------------

    def _report_candidate(
        self, candidates: Sequence[GraspCandidate], chosen: GraspCandidate
    ) -> None:
        """Вывести сводку по кандидатам и выбранному углу подхода."""
        valid = [candidate for candidate in candidates if candidate.valid]
        print(
            f"  Кандидатов: {len(candidates)}, валидных: {len(valid)}; "
            f"выбран угол {math.degrees(chosen.yaw):+.1f}° "
            f"(отклонение {chosen.delta_deg:+.1f}°)"
        )
        for candidate in valid:
            marker = "*" if candidate is chosen else " "
            print(f"   {marker} {candidate.summary()}")


def build_executor(node, params: GraspParams, callback_group=None):
    """Собрать полный пайплайн захвата для заданной ноды и руки.

    Возвращает кортеж `(moveit, scene, generator, gripper, executor)`.
    """
    from pymoveit2 import MoveIt2
    from tf2_ros import Buffer, TransformListener

    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    moveit = MoveIt2(
        node=node,
        joint_names=list(params.robot.joints),
        base_link_name=params.robot.base_link,
        end_effector_name=params.robot.ee_link,
        group_name=params.robot.group_name,
        callback_group=callback_group,
    )
    moveit.max_velocity = params.planning.max_velocity
    moveit.max_acceleration = params.planning.max_acceleration
    for attribute in ("num_planning_attempts", "allowed_planning_time"):
        try:
            setattr(moveit, attribute, getattr(params.planning, attribute))
        except AttributeError:
            pass

    scene = SceneManager(moveit, tf_buffer, params, node)
    generator = GraspGenerator(moveit, params, node=node)
    gripper = GripperClient(node, params, callback_group=callback_group)
    executor = PickPlaceExecutor(moveit, scene, generator, gripper, params, node)
    return moveit, scene, generator, gripper, executor