"""ROS 2 нода для управления роботом. Получает команды от Node.js киоска."""

import json
import threading
from typing import Optional

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from .moveit_client import MoveItClient

EXECUTE_TOPIC = "/barista/execute_order"
STATUS_TOPIC = "/barista/order_status"
MOVE_TIMEOUT_SEC = 30.0


class RobotNode(Node):
    """Нода управления роботом."""

    def __init__(self):
        super().__init__("barista_robot")
        self._command_lock = threading.Lock()
        self._callback_group = ReentrantCallbackGroup()

        # MoveIt-клиент: pymoveit2 требует spin в MultiThreadedExecutor,
        # поэтому callback_group передаётся общий reentrant.
        self.moveit_client = MoveItClient(
            self,
            group_name="left_arm",
            callback_group=self._callback_group,
        )

        # Публикация статусов обратно в Node.js.
        self.status_pub = self.create_publisher(String, STATUS_TOPIC, 10)

        # Подписка на команды от Node.js.
        self.command_sub = self.create_subscription(
            String,
            EXECUTE_TOPIC,
            self.execute_order_callback,
            10,
            callback_group=self._callback_group,
        )

        self.get_logger().info("Robot node initialized")

    def execute_order_callback(self, msg: String):
        """Обработать команду от оркестратора."""
        command_id = None
        action = None
        try:
            command = json.loads(msg.data)
            if not isinstance(command, dict):
                raise ValueError("Команда должна быть JSON-объектом")
            command_id = command.get("id")
            action = command.get("action")
            params = command.get("params") or {}
            self.get_logger().info(f"Получена команда: {command}")

            with self._command_lock:
                self._execute_command(action, params, command_id)
        except Exception as e:
            self.get_logger().error(f"Ошибка выполнения команды: {e}")
            self.publish_status(
                "error",
                {"message": str(e)},
                command_id=command_id,
                action=action,
            )

    def _execute_command(self, action, params, command_id):
        if not isinstance(params, dict):
            raise ValueError("params должен быть объектом")

        if action == "move_to":
            success = self.moveit_client.move_to_pose(
                x=params["x"],
                y=params["y"],
                z=params["z"],
                qx=params.get("qx", 0.0),
                qy=params.get("qy", 0.0),
                qz=params.get("qz", 0.0),
                qw=params.get("qw", 1.0),
                timeout=params.get("timeout", MOVE_TIMEOUT_SEC),
            )
            self._publish_move_result(
                "move_completed", "move_failed", success, command_id, action
            )
        elif action == "home":
            success = self.moveit_client.home(
                timeout=params.get("timeout", MOVE_TIMEOUT_SEC)
            )
            self._publish_move_result(
                "home_completed", "home_failed", success, command_id, action
            )
        elif action == "close_gripper":
            self.moveit_client.close_gripper()
            self.publish_status("gripper_closed", command_id=command_id, action=action)
        elif action == "open_gripper":
            self.moveit_client.open_gripper()
            self.publish_status("gripper_opened", command_id=command_id, action=action)
        elif action == "press_button":
            self.moveit_client.press_button()
            self.publish_status("button_pressed", command_id=command_id, action=action)
        elif action == "wait":
            self.moveit_client.wait_for_duration(params.get("seconds", 1.0))
            self.publish_status("wait_completed", command_id=command_id, action=action)
        else:
            self.get_logger().error(f"Неизвестная команда: {action}")
            self.publish_status(
                "unknown_command",
                {"message": f"Неизвестная команда: {action}"},
                command_id=command_id,
                action=action,
            )

    def _publish_move_result(
        self, success_status, failure_status, success, command_id, action
    ):
        if success:
            self.publish_status(success_status, command_id=command_id, action=action)
            return
        extra = {
            "message": self.moveit_client.last_error or "Команда не выполнена",
            "code": self.moveit_client.last_error_code or "HARDWARE",
        }
        self.publish_status(failure_status, extra, command_id=command_id, action=action)

    def publish_status(
        self,
        status: str,
        extra: Optional[dict] = None,
        command_id=None,
        action=None,
    ):
        """Опубликовать статус выполнения."""
        data = {"status": status}
        if command_id is not None:
            data["id"] = command_id
        if action is not None:
            data["action"] = action
        if extra:
            data.update(extra)
        msg = String()
        msg.data = json.dumps(data)
        self.status_pub.publish(msg)
        self.get_logger().info(f"Статус: {status}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.moveit_client.destroy()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
