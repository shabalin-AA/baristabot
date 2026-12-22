"""Обёртка над pymoveit2 для управления роботом OpenArm."""

import time
from typing import Optional

import pymoveit2
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

ARM = "left"
JOINT_NAMES = [f"openarm_{ARM}_joint{i}" for i in range(1, 8)]
BASE_LINK = f"openarm_{ARM}_base_link"
EE_LINK = f"openarm_{ARM}_ee_base_link"

# Коды ошибок MoveIt (moveit_msgs/msg/MoveItErrorCode).
TIMED_OUT = -6
COLLISION_CODES = {-10, -11, -12, -22}
NO_IK_SOLUTION = -31

DEFAULT_TIMEOUT_SEC = 10.0
DEFAULT_EXECUTION_TIMEOUT_SEC = 30.0
GRIPPER_DELAY_SEC = 0.3


class MoveItClient:
    """Высокоуровневый клиент MoveIt."""

    def __init__(self, node: Node, group_name: str = "left_arm", callback_group=None):
        self.node = node
        self.group_name = group_name
        self.joint_names = list(JOINT_NAMES)
        self.base_link = BASE_LINK
        self.end_effector_link = EE_LINK
        self.last_error: Optional[str] = None
        self.last_error_code: Optional[str] = None

        kwargs = {
            "node": node,
            "joint_names": self.joint_names,
            "base_link_name": self.base_link,
            "end_effector_name": self.end_effector_link,
            "group_name": group_name,
        }
        if callback_group is not None:
            kwargs["callback_group"] = callback_group
        self.moveit2 = pymoveit2.MoveIt2(**kwargs)

    def _clear_error(self) -> None:
        self.last_error = None
        self.last_error_code = None

    def _set_error(self, code: str, message: str) -> None:
        self.last_error_code = code
        self.last_error = message

    def _moveit_error_code(self) -> Optional[int]:
        try:
            code = self.moveit2.get_last_execution_error_code()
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

    def _failure_message(self) -> Optional[str]:
        failure = getattr(self.moveit2, "last_failure", None)
        if callable(failure):
            try:
                failure = failure()
            except Exception:
                return None
        if failure is None:
            return None
        text = str(failure).strip()
        return text or None

    def _classify_error(self, default_code: str) -> tuple[str, str]:
        code = self._moveit_error_code()
        message = self._failure_message()
        if code == NO_IK_SOLUTION:
            return "UNREACHABLE", message or f"IK не нашёл решение (код MoveIt {code})"
        if code in COLLISION_CODES:
            return "COLLISION", message or f"Коллизия при планировании (код MoveIt {code})"
        if code == TIMED_OUT:
            return "TIMEOUT", message or f"MoveIt превысил таймаут (код MoveIt {code})"
        if code is not None:
            return "HARDWARE", message or f"MoveIt завершился с кодом {code}"
        return default_code, message or "MoveIt не выполнил команду"

    def _wait_executed(self, timeout: float) -> bool:
        executed = bool(self.moveit2.wait_until_executed(timeout_sec=timeout))
        if executed:
            return True
        code, message = self._classify_error("TIMEOUT")
        self._set_error(code, message)
        return False

    def move_to_pose(
        self,
        x: float,
        y: float,
        z: float,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
        qw: float = 1.0,
        timeout: float = DEFAULT_TIMEOUT_SEC,
    ) -> bool:
        """Переместить кисть в позицию. Возвращает True при успехе."""
        self._clear_error()
        # Ждём актуальное состояние суставов
        if not self.moveit2.wait_for_joint_state(timeout_sec=2.0):
            self._set_error("HARDWARE", "Нет данных /joint_states")
            return False
        goal = PoseStamped()
        goal.header.frame_id = self.base_link
        try:
            goal.header.stamp = self.node.get_clock().now().to_msg()
        except Exception:
            pass
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = float(z)
        goal.pose.orientation.x = float(qx)
        goal.pose.orientation.y = float(qy)
        goal.pose.orientation.z = float(qz)
        goal.pose.orientation.w = float(qw)

        accepted = bool(self.moveit2.move_to_pose(pose=goal, timeout_sec=timeout))
        if not accepted:
            code, message = self._classify_error("HARDWARE")
            self._set_error(code, message)
            return False
        return self._wait_executed(timeout)

    def move_to_joint_positions(self, positions: list[float], timeout: float = DEFAULT_TIMEOUT_SEC) -> bool:
        """Переместить суставы в заданные позиции."""
        self._clear_error()
        accepted = bool(self.moveit2.move_to_configuration(positions, timeout_sec=timeout))
        if not accepted:
            code, message = self._classify_error("HARDWARE")
            self._set_error(code, message)
            return False
        return self._wait_executed(timeout)

    def home(self, timeout: float = DEFAULT_EXECUTION_TIMEOUT_SEC) -> bool:
        """Вернуть руку в исходное положение (все суставы в нули)."""
        return self.move_to_joint_positions([0.0] * len(self.joint_names), timeout=timeout)

    def close_gripper(self) -> bool:
        """Закрыть gripper (пока мок)."""
        self._clear_error()
        self.node.get_logger().info("closeGripper (мок)")
        return True

    def open_gripper(self) -> bool:
        """Открыть gripper (пока мок)."""
        self._clear_error()
        self.node.get_logger().info("openGripper (мок)")
        return True

    def press_button(self) -> bool:
        """Нажать кнопку кофемашины (пока мок)."""
        self._clear_error()
        self.node.get_logger().info("pressButton (мок)")
        return True

    def wait_for_duration(self, seconds: float) -> None:
        """Ждать указанное время."""
        time.sleep(max(0.0, float(seconds)))

    def destroy(self) -> None:
        """Освободить ресурсы pymoveit2."""
        try:
            self.moveit2.destroy()
        except Exception:
            pass
