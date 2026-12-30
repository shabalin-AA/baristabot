"""Высокоуровневые примитивы действия: pick, place, move_to, home, wait.

Оркестрирует вызовы `scene_manager`, `grasp_planner`, `moveit_interface` и
`gripper`, возвращая структурированный `Result` для каждого примитива.

Последовательность захвата (`pick_object`):
  1. открыть гриппер;
  2. `pre_grasp` обычным планировщиком с учётом коллизий;
  3. линейный наезд на объект (`grasp`) с отключённой проверкой коллизий —
     иначе MoveIt прервёт траекторию, когда пальцы начнут обхватывать цилиндр;
  4. прикрепить объект в `PlanningScene` и сжать гриппер;
  5. линейный подъём (`lift`) с учётом коллизий.

Последовательность постановки (`place_object`):
  подход к `place_pre` -> линейный спуск в `place` без проверки коллизий ->
  detach и открытие гриппера -> доставка объекта в симулятор -> отход вверх.

MoveIt Task Constructor не используется: только `pymoveit2`.

⚠️ `press_button`, `tamp_object` и `pour_liquid` пока заглушки: геометрия
оборудования (кофемашина, темпер, питчер) не описана в `config/grasp_params.yaml`,
поэтому координаты выдумывать нельзя. См. `app/docs/py/kiosk-robot-bridge.md`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Sequence

from .config_loader import GraspParams
from .grasp_planner import (
    GRASP,
    LIFT,
    PLACE,
    PLACE_PRE,
    PRE_GRASP,
    GraspCandidate,
    GraspPlanner,
    ObjectSpec,
)
from .gripper import GripperClient, MuJoCoFreeJointClient
from .moveit_interface import MoveItInterface
from .scene_manager import SceneManager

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
    """Структурированный статус выполнения примитива."""

    SUCCESS = "SUCCESS"
    IK_FAILED = "IK_FAILED"
    PLANNING_FAILED = "PLANNING_FAILED"
    EXECUTION_FAILED = "EXECUTION_FAILED"
    GRIPPER_FAILED = "GRIPPER_FAILED"
    NO_CANDIDATE = "NO_CANDIDATE"
    NOT_IMPLEMENTED = "NOT_IMPLEMENTED"


@dataclass
class Result:
    """Результат выполнения примитива.

    Attributes:
        status: итоговый статус (`Status.SUCCESS` при успехе).
        message: человекочитаемое описание (пусто при успехе).
        error_code: числовой код ошибки MoveIt (если применимо).
        candidate: выбранный кандидат захвата (для диагностики).
        steps: список фактически выполненных шагов.
    """

    status: Status = Status.SUCCESS
    message: str = ""
    error_code: Optional[int] = None
    candidate: Optional[GraspCandidate] = None
    steps: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """Успех ли."""
        return self.status is Status.SUCCESS

    def add(self, step: str) -> None:
        """Зафиксировать выполненный шаг."""
        self.steps.append(step)

    def fail(
        self,
        status: Status,
        message: str,
        error_code: Optional[int] = None,
    ) -> "Result":
        """Пометить результат как неуспешный и вернуть его."""
        self.status = status
        self.message = message
        self.error_code = error_code
        return self


class ActionExecutor:
    """Выполняет атомарные примитивы действия над объектами и пространством."""

    def __init__(
        self,
        moveit: MoveItInterface,
        scene: SceneManager,
        planner: GraspPlanner,
        gripper: GripperClient,
        params: GraspParams,
        node=None,
    ):
        """Создать исполнитель.

        Args:
            moveit: интерфейс MoveIt (движения и planning scene).
            scene: менеджер сцены (TF, collision objects, attach/detach).
            planner: генератор поз захвата.
            gripper: клиент гриппера.
            params: конфигурация пайплайна.
            node: ROS 2 нода (для логов).
        """
        self._moveit = moveit
        self._scene = scene
        self._planner = planner
        self._gripper = gripper
        self._params = params
        self._node = node
        self._active_object_id: Optional[str] = None
        # Клиент свободных тел MuJoCo: нужен для постановки объекта в целевую
        # точку (attach переносит тело только в модели MoveIt).
        self._free_joints: Optional[MuJoCoFreeJointClient] = (
            MuJoCoFreeJointClient(node, params) if node is not None else None
        )
        # Последний успешно выполненного захвата кандидат и объект: они нужны
        # постановке, которая продолжает ту же кинематическую цепочку.
        self._last_candidate: Optional[GraspCandidate] = None
        self._last_object: Optional[ObjectSpec] = None

    # ------------------------------------------------------------------
    # Вспомогательное
    # ------------------------------------------------------------------

    def _log(self, message: str) -> None:
        """Вывести сообщение через логгер ноды."""
        if self._node is not None:
            self._node.get_logger().info(message)
        else:
            print(message)

    def object_spec(
        self,
        name: str,
        mode: str = "side",
        place_target: Optional[Sequence[float]] = None,
    ) -> ObjectSpec:
        """Сформировать `ObjectSpec` объекта из секции `scene` конфига.

        Args:
            name: имя объекта в конфиге (`cup`, `table`, ...).
            mode: режим захвата — `side` или `top`.
            place_target: цель постановки в `base_link` (опционально).

        Returns:
            Описание объекта с центром, переведённым в `base_link`.
        """
        config = self._params.scene[name]
        center = self._scene.to_base(config.position, config.frame)
        height = radius = 0.0
        if config.type == "cylinder" and len(config.size) == 2:
            height, radius = config.size
        return ObjectSpec(
            id=config.id,
            mode=mode,
            center=center,
            height=height,
            radius=radius,
            place_target=tuple(place_target) if place_target is not None else None,
        )

    def scene_position(self, name: str):
        """Координата объекта из конфига в `base_link` (добавляя его в сцену)."""
        return self._scene.add_from_config(name)

    # ------------------------------------------------------------------
    # Захват
    # ------------------------------------------------------------------

    def pick_object(
        self,
        object_spec: ObjectSpec,
        place_target: Optional[Sequence[float]] = None,
    ) -> Result:
        """Захватить объект и поднять его над столом.

        Args:
            object_spec: описание объекта (центр в `base_link`).
            place_target: цель постановки в `base_link` (опционально).

        Returns:
            `Result` со списком выполненных шагов; при сбое внешний
            оркестратор может поправить координаты и вызвать метод повторно.
        """
        result = Result()

        candidates = self._planner.generate(object_spec, place_target)
        candidate = self._planner.best(candidates)
        result.candidate = candidate

        if candidate is None:
            # Ни один кандидат не достижим: сначала проверяем, работает ли
            # IK-путь вообще, иначе координаты точек ни о чём не говорят.
            self._planner.self_test()
            nearest = min(candidates, key=lambda item: abs(item.delta_deg))
            self._log(self._planner.describe(nearest))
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
            self._moveit.restore_collision_state()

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
        переносит его только в модели MoveIt. Для реального робота нужно
        `place.teleport: false`.
        """
        result = Result()
        candidate = self._last_candidate
        if candidate is None:
            return result.fail(
                Status.PLANNING_FAILED,
                "place_object вызван до успешного pick_object",
            )

        if place_target is not None:
            candidate = self._planner.retarget_place(candidate, place_target)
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
            self._moveit.restore_collision_state()

    def _teleport(
        self, obj_id: str, place_target: Optional[Sequence[float]]
    ) -> bool:
        """Записать позу свободного тела MuJoCo в целевую точку."""
        if self._free_joints is None or place_target is None:
            return False
        world = self._scene.to_world(place_target)
        return self._free_joints.set_pose(obj_id, world)

    def reset_scene_object(self, name: str) -> bool:
        """Вернуть объект сцены в исходную точку из конфига.

        Нужно для повторяемости: planning scene при каждом запуске получает
        объект в позиции из `scene`, а симулятор помнит, куда его поставил
        предыдущий прогон.
        """
        if self._free_joints is None:
            return False
        config = self._params.scene[name]
        return self._free_joints.set_pose(config.id, config.position, config.frame)

    # ------------------------------------------------------------------
    # Пространственные примитивы
    # ------------------------------------------------------------------

    def move_to_pose(
        self,
        position: Sequence[float],
        quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        frame: Optional[str] = None,
        cartesian: bool = False,
    ) -> Result:
        """Переместить кисть в позу без захвата.

        Args:
            position: `[x, y, z]` в `frame`.
            quat_xyzw: ориентация кисти (xyzw).
            frame: фрейм цели (по умолчанию `base_link` руки).
            cartesian: линейный режим движения.

        Returns:
            `Result` с кодом ошибки MoveIt при неудаче.
        """
        result = Result()
        moved = self._moveit.move_to_pose(
            position=position,
            quat_xyzw=quat_xyzw,
            frame_id=frame or self._params.robot.base_link,
            cartesian=cartesian,
        )
        if not moved:
            code, message = self._error_code_and_message()
            status = Status.EXECUTION_FAILED
            if code == IK_FAILED_CODE:
                status = Status.IK_FAILED
            elif code in COLLISION_CODES:
                status = Status.PLANNING_FAILED
            elif code == TIMED_OUT_CODE:
                status = Status.EXECUTION_FAILED
            elif code is not None:
                status = Status.PLANNING_FAILED
            return result.fail(status, message or "Не удалось выполнить движение", code)
        result.add("move_to_pose")
        return result

    def home(self) -> Result:
        """Вернуть руку в исходное положение (все суставы в нули)."""
        result = Result()
        if not self._moveit.home():
            code, message = self._error_code_and_message()
            return result.fail(
                Status.EXECUTION_FAILED, message or "Не удалось вернуться в home", code
            )
        result.add("home")
        return result

    def wait(self, seconds: float) -> Result:
        """Пауза на заданное время (дозирование, ожидание готовности)."""
        result = Result()
        delay = max(0.0, float(seconds))
        time.sleep(delay)
        result.add(f"wait:{delay:.2f}s")
        return result

    def open_gripper(self) -> Result:
        """Открыть гриппер."""
        result = Result()
        if not self._gripper.open():
            return result.fail(Status.GRIPPER_FAILED, "Не удалось открыть гриппер")
        result.add("gripper:open")
        return result

    def close_gripper(self, preset: Optional[float] = None) -> Result:
        """Сжать гриппер.

        Args:
            preset: значение сустава пальцев; по умолчанию `gripper.cup_closed`.
        """
        result = Result()
        target = preset if preset is not None else self._params.gripper.cup_closed
        if not self._gripper.set(target):
            return result.fail(Status.GRIPPER_FAILED, "Не удалось сжать гриппер")
        result.add("gripper:close")
        return result

    # ------------------------------------------------------------------
    # Заглушки: геометрия оборудования не описана в конфиге
    # ------------------------------------------------------------------

    def press_button(
        self,
        pose: Optional[Sequence[float]] = None,
        depth_mm: float = 0.0,
        retract_mm: float = 0.0,
    ) -> Result:
        """Нажать кнопку кофемашины.

        ⚠️ Заглушка: координаты кнопки и глубина нажатия не описаны в
        `config/grasp_params.yaml`, поэтому Cartesian-путь внутрь не строится.
        Для реализации нужны `press`-точки оборудования в конфиге.
        """
        return Result().fail(
            Status.NOT_IMPLEMENTED,
            "press_button ещё не реализован: добавь позу кнопки в config/grasp_params.yaml",
        )

    def tamp_object(
        self,
        pose: Optional[Sequence[float]] = None,
        depth_mm: float = 0.0,
        force_limit: float = 0.0,
    ) -> Result:
        """Темпировать кофе вPortafilter.

        ⚠️ Заглушка: поза темпера и усилие не описаны в конфиге.
        """
        return Result().fail(
            Status.NOT_IMPLEMENTED,
            "tamp_object ещё не реализован: добавь позу темпера в config/grasp_params.yaml",
        )

    def pour_liquid(
        self,
        pose: Optional[Sequence[float]] = None,
        tilt_deg: float = 0.0,
        duration_sec: float = 0.0,
    ) -> Result:
        """Налить жидкость из питчера.

        ⚠️ Заглушка: поза питчера и угол наклона не описаны в конфиге.
        """
        return Result().fail(
            Status.NOT_IMPLEMENTED,
            "pour_liquid ещё не реализован: добавь позу питчера в config/grasp_params.yaml",
        )

    # ------------------------------------------------------------------
    # Выполнение шагов
    # ------------------------------------------------------------------

    def _move(self, waypoint, cartesian: bool, avoid_collisions: bool = True) -> bool:
        """Переместить кисть в точку траектории.

        `MoveItInterface.move_to_pose` с `wait_execution=True` уже ждёт
        завершения движения, поэтому отдельный `wait_until_executed` здесь не
        вызывается: он приходил бы на уже завершённую (IDLE) операцию и
        возвращал `False` — успешный шаг считался бы провальным
        ("Cannot wait until motion is executed (no motion is in progress)").
        """
        if cartesian:
            self._moveit.set_cartesian_avoid_collisions(avoid_collisions)

        return bool(
            self._moveit.move_to_pose(
                position=tuple(waypoint.position),
                quat_xyzw=tuple(waypoint.quat_xyzw),
                frame_id=self._params.robot.base_link,
                cartesian=cartesian,
            )
        )

    def _error_code_and_message(self):
        """Код и сообщение последней ошибки MoveIt."""
        code = self._moveit.last_moveit_error_code()
        message = self._moveit.last_failure_message()
        return code, message

    def _classify_move_failure(self, result: Result, step: str) -> Result:
        """Определить причину провала движения по коду ошибки MoveIt."""
        code = self._moveit.last_moveit_error_code()
        message = self._moveit.last_failure_message() or f"Сбой шага {step}"
        if code == IK_FAILED_CODE:
            return result.fail(Status.IK_FAILED, f"{step}: {message}", code)
        if code in COLLISION_CODES:
            return result.fail(Status.PLANNING_FAILED, f"{step}: {message}", code)
        if code == TIMED_OUT_CODE:
            return result.fail(Status.EXECUTION_FAILED, f"{step}: {message}", code)
        if code is not None:
            return result.fail(Status.PLANNING_FAILED, f"{step}: {message}", code)
        return result.fail(Status.EXECUTION_FAILED, f"{step}: {message}", code)

    # ------------------------------------------------------------------
    # Диагностика
    # ------------------------------------------------------------------

    def _report_candidate(
        self, candidates: Sequence[GraspCandidate], chosen: GraspCandidate
    ) -> None:
        """Вывести сводку по кандидатам и выбранному углу подхода."""
        valid = [candidate for candidate in candidates if candidate.valid]
        self._log(
            f"Кандидатов: {len(candidates)}, валидных: {len(valid)}; "
            f"выбран угол {math.degrees(chosen.yaw):+.1f}° "
            f"(отклонение {chosen.delta_deg:+.1f}°)"
        )
        for candidate in valid:
            marker = "*" if candidate is chosen else " "
            self._log(f" {marker} {candidate.summary()}")