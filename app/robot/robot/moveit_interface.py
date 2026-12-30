"""Тонкая обёртка над `pymoveit2.MoveIt2`: чистая кинематика без захвата.

Ответственность модуля:
  * создание `MoveIt2` с параметрами руки из конфига и применение настроек
    планирования (скорость, ускорение, число попыток, время планирования);
  * движение в позу (`move_to_pose`) и в конфигурацию суставов
    (`move_to_joint_positions`) с ожиданием завершения и линейным (cartesian)
    режимом;
  * доступ к planning scene для примитивов коллизий и attach/detach
    (тонкие прокси, чтобы `scene_manager` не depended на детали pymoveit2);
  * классификация кодов ошибок `moveit_msgs/msg/MoveItErrorCode` в человекочитаемые
    коды (`UNREACHABLE`, `COLLISION`, `TIMEOUT`, `HARDWARE`).

Запрещено: логика захвата, генерация поз и работа с гриппером — они живут в
`grasp_planner`, `scene_manager` и `action_executor`.
"""

from __future__ import annotations

import time
from typing import Any, List, Optional, Sequence, Tuple

import pymoveit2

from .config_loader import GraspParams

# Коды ошибок moveit_msgs/msg/MoveItErrorCode (Humble).
IK_FAILED_CODE = -31  # NO_IK_SOLUTION
COLLISION_CODES = frozenset(
    {
        -10,  # START_STATE_IN_COLLISION
        -11,  # START_STATE_VIOLATES_PATH_CONSTRAINTS
        -12,  # GOAL_IN_COLLISION
        -13,  # GOAL_VIOLATES_PATH_CONSTRAINTS
        -22,  # PLAN_EXCEPTION? (в Humble также встречается при самоколлизиях)
    }
)
TIMED_OUT_CODE = -6

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]


class MoveItInterface:
    """Низкоуровневый доступ к MoveIt для одной руки."""

    def __init__(
        self,
        node,
        params: GraspParams,
        callback_group=None,
    ):
        """Создать интерфейс руки.

        Args:
            node: ROS 2 нода, к которой привязывается `MoveIt2`.
            params: конфигурация пайплайна (`config_loader.load_params()`).
            callback_group: группа коллбэков для ROS-сущностей pymoveit2.
        """
        self._node = node
        self._params = params
        robot = params.robot

        kwargs = {
            "node": node,
            "joint_names": list(robot.joints),
            "base_link_name": robot.base_link,
            "end_effector_name": robot.ee_link,
            "group_name": robot.group_name,
        }
        if callback_group is not None:
            kwargs["callback_group"] = callback_group
        self.moveit2 = pymoveit2.MoveIt2(**kwargs)

        self._apply_planning_settings()

        self.last_error: Optional[str] = None
        self.last_error_code: Optional[str] = None

    # ------------------------------------------------------------------
    # Настройки планирования
    # ------------------------------------------------------------------

    def _apply_planning_settings(self) -> None:
        """Применить параметры планирования, если они есть в этой версии pymoveit2.

        В актуальном pymoveit2 `max_velocity` / `max_acceleration` /
        `num_planning_attempts` / `allowed_planning_time` не являются атрибутами
        класса — они проставляются в `request` цели `move_action`. Поэтому
        настройки применяются по возможности и молча пропускаются, если API
        их не поддерживает (тогда действуют дефолты move_group).
        """
        planning = self._params.planning
        for attribute, value in (
            ("max_velocity", planning.max_velocity),
            ("max_acceleration", planning.max_acceleration),
            ("num_planning_attempts", planning.num_planning_attempts),
            ("allowed_planning_time", planning.allowed_planning_time),
        ):
            try:
                setattr(self.moveit2, attribute, value)
            except (AttributeError, TypeError):
                pass

        request = getattr(self.moveit2, "_MoveIt2__move_action_goal", None)
        if request is not None:
            try:
                request.request.max_velocity_scaling_factor = 1.0
                request.request.max_acceleration_scaling_factor = 1.0
                request.request.num_planning_attempts = (
                    planning.num_planning_attempts
                )
                request.request.allowed_planning_time = (
                    planning.allowed_planning_time
                )
            except (AttributeError, TypeError):
                pass

    # ------------------------------------------------------------------
    # Свойства руки
    # ------------------------------------------------------------------

    @property
    def base_link(self) -> str:
        """Имя базового линка руки."""
        return self._params.robot.base_link

    @property
    def ee_link(self) -> str:
        """Имя конечного звена (ee) руки."""
        return self._params.robot.ee_link

    @property
    def joint_names(self) -> List[str]:
        """Имена суставов руки."""
        return list(self._params.robot.joints)

    # ------------------------------------------------------------------
    # Ошибки
    # ------------------------------------------------------------------

    def _clear_error(self) -> None:
        self.last_error = None
        self.last_error_code = None

    def _set_error(self, code: str, message: str) -> None:
        self.last_error_code = code
        self.last_error = message

    def last_moveit_error_code(self) -> Optional[int]:
        """Числовой код последней ошибки MoveIt (или None)."""
        getter = getattr(self.moveit2, "get_last_execution_error_code", None)
        if not callable(getter):
            return None
        try:
            code = getter()
        except Exception:
            return None
        if code is None:
            return None
        if hasattr(code, "val"):
            code = code.val
        try:
            return int(code)
        except (TypeError, ValueError):
            return None

    def last_failure_message(self) -> Optional[str]:
        """Текст последней ошибки исполнения (или None)."""
        failure = getattr(self.moveit2, "last_failure", None)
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

    def classify_error(self, default_code: str) -> Tuple[str, str]:
        """Сопоставить код MoveIt с кодом уровня приложения.

        Returns:
            `(code, message)`, где `code` — один из `UNREACHABLE`, `COLLISION`,
            `TIMEOUT`, `HARDWARE` или `default_code`.
        """
        code = self.last_moveit_error_code()
        message = self.last_failure_message()
        if code == IK_FAILED_CODE:
            return "UNREACHABLE", message or f"IK не нашёл решение (код MoveIt {code})"
        if code in COLLISION_CODES:
            return "COLLISION", message or f"Коллизия при планировании (код MoveIt {code})"
        if code == TIMED_OUT_CODE:
            return "TIMEOUT", message or f"MoveIt превысил таймаут (код MoveIt {code})"
        if code is not None:
            return "HARDWARE", message or f"MoveIt завершился с кодом {code}"
        return default_code, message or "MoveIt не выполнил команду"

    # ------------------------------------------------------------------
    # Движение
    # ------------------------------------------------------------------

    def wait_for_joint_state(self, timeout_sec: float = 2.0) -> bool:
        """Дождаться первых сообщений `/joint_states`."""
        return bool(self.moveit2.wait_for_joint_state(timeout_sec=timeout_sec))

    def move_to_pose(
        self,
        position: Sequence[float],
        quat_xyzw: Sequence[float],
        frame_id: Optional[str] = None,
        cartesian: bool = False,
        timeout_sec: Optional[float] = None,
        wait_execution: bool = True,
    ) -> bool:
        """Переместить кисть в позу.

        Args:
            position: `[x, y, z]` в `frame_id`.
            quat_xyzw: ориентация кисти в формате xyzw.
            frame_id: фрейм цели (по умолчанию `base_link` руки).
            cartesian: линейный режим (прямая траектория Tool Center Point).
            timeout_sec: таймаут планирования.
            wait_execution: ждать ли завершения движения. По умолчанию `True`.
                `move_to_pose()` pymoveit2 только отправляет цель контроллеру
                (`__execute_before_deadline` -> `execute`), поэтому ожидание
                здесь необходимо; `False` нужен, если вызывающий код ждёт сам.

        Returns:
            `True`, если траектория спланирована и исполнена.
        """
        self._clear_error()
        planning = self._params.planning
        kwargs = {
            "position": tuple(float(value) for value in position),
            "quat_xyzw": tuple(float(value) for value in quat_xyzw),
            "frame_id": frame_id or self.base_link,
            "cartesian": bool(cartesian),
            "timeout_sec": timeout_sec if timeout_sec is not None else planning.timeout_sec,
        }
        if cartesian:
            kwargs["cartesian_max_step"] = planning.cartesian_max_step
            kwargs["cartesian_fraction_threshold"] = (
                planning.cartesian_fraction_threshold
            )
        accepted = bool(self.moveit2.move_to_pose(**kwargs))
        if not accepted:
            code, message = self.classify_error("HARDWARE")
            self._set_error(code, message)
            return False
        if not wait_execution:
            return True
        return self.wait_until_executed(planning.execution_timeout_sec)

    def move_to_joint_positions(
        self,
        positions: Sequence[float],
        timeout_sec: Optional[float] = None,
        wait_execution: bool = True,
    ) -> bool:
        """Переместить суставы руки в заданные позиции.

        Args:
            positions: целевые значения суставов в радианах.
            timeout_sec: таймаут планирования.
            wait_execution: ждать ли завершения движения (см. `move_to_pose`).

        Returns:
            `True`, если траектория спланирована и исполнена.
        """
        self._clear_error()
        planning = self._params.planning
        accepted = bool(
            self.moveit2.move_to_configuration(
                [float(value) for value in positions],
                timeout_sec=(
                    timeout_sec if timeout_sec is not None else planning.timeout_sec
                ),
            )
        )
        if not accepted:
            code, message = self.classify_error("HARDWARE")
            self._set_error(code, message)
            return False
        if not wait_execution:
            return True
        return self.wait_until_executed(planning.execution_timeout_sec)

    def home(self, timeout_sec: Optional[float] = None) -> bool:
        """Вернуть руку в исходное положение (все суставы в нули)."""
        return self.move_to_joint_positions(
            [0.0] * len(self.joint_names), timeout_sec=timeout_sec
        )

    def wait_until_executed(self, timeout_sec: Optional[float] = None) -> bool:
        """Дождаться завершения последней команды исполнения."""
        executed = bool(
            self.moveit2.wait_until_executed(timeout_sec=timeout_sec)
        )
        if executed:
            return True
        code, message = self.classify_error("TIMEOUT")
        self._set_error(code, message)
        return False

    # ------------------------------------------------------------------
    # Cartesian: управление проверкой коллизий
    # ------------------------------------------------------------------

    def set_cartesian_avoid_collisions(self, value: bool) -> None:
        """Управлять `avoid_collisions` для линейных участков пути.

        В pymoveit2 это поле запроса `compute_cartesian_path`; если API его не
        exposes, вызов молча пропускается.
        """
        request = getattr(self.moveit2, "_MoveIt2__cartesian_path_request", None)
        if request is None:
            return
        try:
            request.avoid_collisions = bool(value)
        except (AttributeError, TypeError):
            pass

    def restore_collision_state(self) -> None:
        """Вернуть проверку коллизий в исходное состояние."""
        self.set_cartesian_avoid_collisions(True)

    # ------------------------------------------------------------------
    # Planning scene (тонкие прокси для scene_manager)
    # ------------------------------------------------------------------

    def add_collision_box(
        self,
        obj_id: str,
        position: Sequence[float],
        size: Sequence[float],
        quat_xyzw: Sequence[float],
        frame_id: str,
    ) -> None:
        """Добавить/заменить box-препятствие в planning scene."""
        self.moveit2.add_collision_box(
            id=obj_id,
            size=tuple(float(value) for value in size),
            position=tuple(float(value) for value in position),
            quat_xyzw=tuple(float(value) for value in quat_xyzw),
            frame_id=frame_id,
        )

    def add_collision_cylinder(
        self,
        obj_id: str,
        position: Sequence[float],
        height: float,
        radius: float,
        quat_xyzw: Sequence[float],
        frame_id: str,
    ) -> None:
        """Добавить/заменить цилиндр в planning scene."""
        self.moveit2.add_collision_cylinder(
            id=obj_id,
            height=float(height),
            radius=float(radius),
            position=tuple(float(value) for value in position),
            quat_xyzw=tuple(float(value) for value in quat_xyzw),
            frame_id=frame_id,
        )

    def remove_collision_object(self, obj_id: str) -> None:
        """Удалить объект из planning scene."""
        self.moveit2.remove_collision_object(obj_id)

    def move_collision(
        self,
        obj_id: str,
        position: Sequence[float],
        quat_xyzw: Sequence[float],
        frame_id: str,
    ) -> None:
        """Передвинуть объект planning scene."""
        self.moveit2.move_collision(
            id=obj_id,
            position=tuple(float(value) for value in position),
            quat_xyzw=tuple(float(value) for value in quat_xyzw),
            frame_id=frame_id,
        )

    def attach_collision_object(
        self,
        obj_id: str,
        link_name: str,
        touch_links: Sequence[str],
    ) -> None:
        """Прикрепить объект к кисти, разрешив контакт только с `touch_links`."""
        self.moveit2.attach_collision_object(
            id=obj_id,
            link_name=link_name,
            touch_links=list(touch_links),
        )

    def detach_collision_object(self, obj_id: str) -> None:
        """Открепить объект от кисти."""
        self.moveit2.detach_collision_object(obj_id)

    def update_planning_scene(self, timeout_sec: float = 1.0) -> bool:
        """Дождаться применения изменений planning scene в move_group."""
        updater = getattr(self.moveit2, "update_planning_scene", None)
        if not callable(updater):
            time.sleep(0.3)
            return True
        try:
            return bool(updater(timeout_sec=timeout_sec))
        except TypeError:
            return bool(updater())
        except Exception:
            time.sleep(0.3)
            return True

    # ------------------------------------------------------------------
    # Завершение работы
    # ------------------------------------------------------------------

    def destroy(self) -> None:
        """Освободить ресурсы pymoveit2."""
        try:
            self.moveit2.destroy()
        except Exception:
            pass