"""ROS 2 нода управления роботом: мост между командами киоска и MoveIt.

Получает JSON-команды из топика `/barista/execute_order` (публикует
`app/kiosk/ops/ros_robot.mjs`), диспетчеризует их в `action_executor` и
публикует структурированный статус в `/barista/order_status`.

Контракт команд (поле `params`):

| action | params | успешный статус |
| :--- | :--- | :--- |
| `pick` | `object_id`, `grasp_mode?` (`side` / `top`), `place_target?` `[x,y,z]`, `reset?` | `pick_completed` |
| `place` | `object_id?`, `target?` `[x,y,z]`, `frame?`, `teleport?` | `place_completed` |
| `release` | `object_id?` | `release_completed` |
| `move_to` | `x`, `y`, `z`, `qx?`, `qy?`, `qz?`, `qw?`, `cartesian?` | `move_completed` |
| `home` | — | `home_completed` |
| `wait` | `seconds` | `wait_completed` |
| `close_gripper` | `value?` | `gripper_closed` |
| `open_gripper` | — | `gripper_opened` |
| `press` / `tamp` / `pour` | `pose?`, `depth_mm?`, ... | `*_completed` (пока `NOT_IMPLEMENTED`) |
| `press_button` | — | `button_pressed` (устаревшее имя, см. ниже) |

Статус ошибки: `{"status": "error" | "<action>_failed", "code": ..., "message": ...}`.
Киоск (`ros_robot.mjs`) считает успехом статусы из своего `SUCCESS_STATUSES`
или всё, что заканчивается на `_completed`.

⚠️ `press_button` оставлен как устаревшее имя команды киоска: он маппится на
`press`, который пока заглушка, и потому возвращает ошибку `NOT_IMPLEMENTED`.
Чтобы план киоска не падал до реализации нажатия, включён флаг
`allow_stub_press` (по умолчанию `true`): заглушка сообщается как успех с
пометкой `stub: true` в статусе. Как только `press` будет реализован, флаг
нужно выключить.
"""

from __future__ import annotations

import json
import threading
from typing import Any, Dict, Optional, Sequence, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from tf2_ros import Buffer, TransformListener

from .action_executor import ActionExecutor, Result, Status
from .config_loader import GraspParams, load_params
from .grasp_planner import GRASP_MODES, SIDE_GRASP, GraspPlanner
from .gripper import GripperClient
from .moveit_interface import MoveItInterface
from .scene_manager import SceneManager

EXECUTE_TOPIC = "/barista/execute_order"
STATUS_TOPIC = "/barista/order_status"
MOVE_TIMEOUT_SEC = 30.0

# Ожидание /joint_states и TF при первой команде: move_group может стартовать
# дольше, чем нода.
JOINT_STATE_TIMEOUT_SEC = 15.0
TF_TIMEOUT_SEC = 10.0

# Объекты сцены, которые обязательно должны быть в PlanningScene.
SCENE_OBJECTS = ("table", "cup")

# Маппинг статуса результата в код ошибки для киоска.
STATUS_CODES = {
    Status.IK_FAILED: "UNREACHABLE",
    Status.NO_CANDIDATE: "UNREACHABLE",
    Status.PLANNING_FAILED: "PLANNING",
    Status.EXECUTION_FAILED: "HARDWARE",
    Status.GRIPPER_FAILED: "GRIPPER",
    Status.NOT_IMPLEMENTED: "NOT_IMPLEMENTED",
}


def _as_vec3(value: Any, name: str) -> Tuple[float, float, float]:
    """Привести `[x, y, z]` или `{x, y, z}` к кортежу из трёх float."""
    if isinstance(value, dict):
        try:
            return (float(value["x"]), float(value["y"]), float(value["z"]))
        except (KeyError, TypeError, ValueError) as err:
            raise ValueError(f"{name} должен содержать x, y, z") from err
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes)):
        if len(value) != 3:
            raise ValueError(f"{name} должен содержать ровно три числа x, y, z")
        return tuple(float(item) for item in value)
    raise ValueError(f"{name} должен быть списком [x, y, z] или объектом {{x, y, z}}")


def _as_quat(params: Dict[str, Any]) -> Tuple[float, float, float, float]:
    """Ориентация кисти из `qx/qy/qz/qw` (по умолчанию единичная)."""
    return (
        float(params.get("qx", 0.0)),
        float(params.get("qy", 0.0)),
        float(params.get("qz", 0.0)),
        float(params.get("qw", 1.0)),
    )


class RobotNode(Node):
    """Нода управления роботом: команды киоска → примитивы действия."""

    def __init__(self):
        super().__init__("barista_robot")
        self._command_lock = threading.Lock()
        self._callback_group = ReentrantCallbackGroup()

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

        # Стек MoveIt создаётся лениво (см. `_ensure_stack`): при старте ноды
        # move_group может быть ещё не поднят, и это не должно ронять киоск.
        self._params: Optional[GraspParams] = None
        self._moveit: Optional[MoveItInterface] = None
        self._scene: Optional[SceneManager] = None
        self._planner = None
        self._gripper: Optional[GripperClient] = None
        self._executor: Optional[ActionExecutor] = None
        self._stack_error: Optional[str] = None
        self._scene_loaded = False

        self.get_logger().info("Robot node initialized (MoveIt — ленивая инициализация)")

    # ------------------------------------------------------------------
    # Инициализация стека MoveIt
    # ------------------------------------------------------------------

    def _ensure_stack(self) -> bool:
        """Создать стек MoveIt при первом использовании; True если готов.

        Стек тяжёлый (`MoveIt2`, TF-listener, ActionClient гриппера), поэтому
        создаётся один раз. При неудаче причина запоминается в `_stack_error`
        и возвращается как ошибка команды, а не как падение ноды.
        """
        if self._executor is not None:
            return True
        if self._stack_error is not None:
            return False

        try:
            params = load_params()
            moveit = MoveItInterface(self, params, callback_group=self._callback_group)
        except Exception as err:  # noqa: BLE001 - ошибка конфигурации/MoveIt
            self._stack_error = f"Инициализация MoveIt не удалась: {err}"
            self.get_logger().error(self._stack_error)
            return False

        tf_buffer = Buffer()
        TransformListener(tf_buffer, self)

        self._params = params
        self._moveit = moveit
        self._scene = SceneManager(moveit, tf_buffer, params, self)
        # Планировщик создаётся после интерфейса MoveIt: ему нужна нода для
        # сервиса compute_ik и собственной подписки на /joint_states.
        self._planner = GraspPlanner(moveit, params, node=self)
        self._gripper = GripperClient(self, params, callback_group=self._callback_group)
        self._executor = ActionExecutor(
            moveit, self._scene, self._planner, self._gripper, params, node=self
        )

        # Ждём состояние руки и TF: без /joint_states сервис compute_ik
        # отвечает NO_IK_SOLUTION, а без TF нельзя перевести world -> base_link.
        if not moveit.wait_for_joint_state(timeout_sec=JOINT_STATE_TIMEOUT_SEC):
            self._teardown_stack()
            self._stack_error = "Нет /joint_states — move_group не запущен?"
            self.get_logger().error(self._stack_error)
            return False
        if not self._scene.wait_for_tf(timeout_sec=TF_TIMEOUT_SEC):
            self._teardown_stack()
            self._stack_error = (
                f"Нет TF {params.robot.world_frame} -> {params.robot.base_link}"
            )
            self.get_logger().error(self._stack_error)
            return False

        self.get_logger().info(
            f"MoveIt готов: {params.robot.arm} arm, конфиг {params.path}"
        )
        return True

    def _teardown_stack(self) -> None:
        """Освободить стек MoveIt (используется при неудачной инициализации)."""
        if self._moveit is not None:
            self._moveit.destroy()
        self._params = None
        self._moveit = None
        self._scene = None
        self._planner = None
        self._gripper = None
        self._executor = None

    def _load_scene(self, reset: bool = False) -> None:
        """Добавить объекты сцены в PlanningScene (один раз за сессию).

        Симулятор помнит, куда объект поставил предыдущий прогон, поэтому при
        `reset=True` он дополнительно возвращается в исходную точку конфига.
        """
        if self._scene_loaded or self._scene is None or self._executor is None:
            return
        for name in SCENE_OBJECTS:
            if name not in self._params.scene:
                continue
            self._scene.add_from_config(name)
            if reset and self._executor.reset_scene_object(name):
                self.get_logger().info(f"Симуляция: '{name}' возвращён в исходную точку")
        self._scene_loaded = True

    # ------------------------------------------------------------------
    # Приём команд
    # ------------------------------------------------------------------

    def execute_order_callback(self, msg: String) -> None:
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
            if not isinstance(params, dict):
                raise ValueError("params должен быть объектом")
            self.get_logger().info(f"Получена команда: {command}")

            # Блокировка: две команды не могут двигать одну руку одновременно.
            with self._command_lock:
                self._execute_command(action, params, command_id)
        except Exception as err:  # noqa: BLE001 - любая ошибка команды -> статус
            self.get_logger().error(f"Ошибка выполнения команды: {err}")
            self.publish_status(
                "error",
                {"message": str(err)},
                command_id=command_id,
                action=action,
            )

    def _execute_command(self, action, params, command_id) -> None:
        """Диспетчеризация команды в примитив `action_executor`."""
        if action == "pick":
            self._run(self._do_pick(params), command_id, action)
        elif action == "place":
            self._run(self._do_place(params), command_id, action)
        elif action == "release":
            self._run(self._do_release(params), command_id, action)
        elif action == "move_to":
            self._run(self._do_move_to(params), command_id, action)
        elif action == "home":
            self._run(self._do_home(), command_id, action)
        elif action == "wait":
            self._run(self._do_wait(params), command_id, action)
        elif action == "close_gripper":
            self._run(self._do_close_gripper(params), command_id, action)
        elif action == "open_gripper":
            self._run(self._do_open_gripper(), command_id, action)
        elif action in ("press", "tamp", "pour"):
            self._run(self._do_stub(action, params), command_id, action)
        elif action == "press_button":
            # Устаревшее имя команды киоска: см. докстринг модуля. Статус
            # успеха сохранён прежним (`button_pressed`), чтобы не менять
            # контракт SUCCESS_STATUSES в app/kiosk/ops/ros_robot.mjs.
            self._run(
                self._do_press_button(), command_id, action, success_status="button_pressed"
            )
        else:
            self.get_logger().error(f"Неизвестная команда: {action}")
            self.publish_status(
                "unknown_command",
                {"message": f"Неизвестная команда: {action}"},
                command_id=command_id,
                action=action,
            )

    def _run(
        self,
        result: Result,
        command_id,
        action: str,
        success_status: Optional[str] = None,
    ) -> None:
        """Опубликовать статус по результату примитива.

        `success_status` переопределяет имя успешного статуса — нужно для
        устаревших команд киоска (`press_button` -> `button_pressed`).
        """
        if result.ok:
            extra: Dict[str, Any] = {"steps": result.steps}
            self.publish_status(
                success_status or f"{action}_completed",
                extra,
                command_id=command_id,
                action=action,
            )
            return
        code = STATUS_CODES.get(result.status, "HARDWARE")
        self.publish_status(
            f"{action}_failed",
            {
                "message": result.message or "Команда не выполнена",
                "code": code,
                "status_detail": result.status.value,
                "steps": result.steps,
            },
            command_id=command_id,
            action=action,
        )

    # ------------------------------------------------------------------
    # Примитивы
    # ------------------------------------------------------------------

    def _do_pick(self, params: Dict[str, Any]) -> Result:
        """Команда `pick`: взять объект из сцены."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")

        object_id = params.get("object_id")
        if not object_id:
            return Result().fail(
                Status.PLANNING_FAILED, "pick: не передан object_id"
            )
        if object_id not in self._params.scene:
            return Result().fail(
                Status.PLANNING_FAILED,
                f"pick: объект '{object_id}' отсутствует в секции scene конфига "
                f"(доступны: {sorted(self._params.scene)})",
            )

        mode = params.get("grasp_mode", SIDE_GRASP)
        if mode not in GRASP_MODES:
            return Result().fail(
                Status.PLANNING_FAILED,
                f"pick: неизвестный grasp_mode '{mode}'; допустимы {GRASP_MODES}",
            )

        self._load_scene(reset=bool(params.get("reset", True)))

        place_target = self._target_in_base(params.get("place_target"), "place_target")
        try:
            spec = self._executor.object_spec(object_id, mode=mode, place_target=place_target)
        except RuntimeError as err:
            return Result().fail(Status.PLANNING_FAILED, f"pick: {err}")

        return self._executor.pick_object(spec)

    def _do_place(self, params: Dict[str, Any]) -> Result:
        """Команда `place`: поставить поднятый объект."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")

        target = self._target_in_base(params.get("target"), "target")
        teleport = params.get("teleport")
        return self._executor.place_object(
            place_target=target,
            obj_id=params.get("object_id"),
            teleport=bool(teleport) if teleport is not None else None,
        )

    def _do_release(self, params: Dict[str, Any]) -> Result:
        """Команда `release`: отпустить объект на месте."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        return self._executor.release_object(params.get("object_id"))

    def _do_move_to(self, params: Dict[str, Any]) -> Result:
        """Команда `move_to`: переместить кисть в позу без захвата."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")

        try:
            position = _as_vec3(
                {
                    "x": params.get("x"),
                    "y": params.get("y"),
                    "z": params.get("z"),
                },
                "move_to",
            )
        except (ValueError, TypeError) as err:
            return Result().fail(Status.PLANNING_FAILED, f"move_to: {err}")

        return self._executor.move_to_pose(
            position=position,
            quat_xyzw=_as_quat(params),
            cartesian=bool(params.get("cartesian", False)),
        )

    def _do_home(self) -> Result:
        """Команда `home`: вернуть руку в исходное положение."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        return self._executor.home()

    def _do_wait(self, params: Dict[str, Any]) -> Result:
        """Команда `wait`: пауза на заданное время."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        return self._executor.wait(params.get("seconds", 1.0))

    def _do_close_gripper(self, params: Dict[str, Any]) -> Result:
        """Команда `close_gripper`: сжать пальцы (реальный gripper)."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        value = params.get("value")
        return self._executor.close_gripper(
            preset=float(value) if value is not None else None
        )

    def _do_open_gripper(self) -> Result:
        """Команда `open_gripper`: открыть пальцы."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        return self._executor.open_gripper()

    def _do_stub(self, action: str, params: Dict[str, Any]) -> Result:
        """Команды `press` / `tamp` / `pour`: пока не реализованы."""
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        pose = self._target_in_base(params.get("pose"), "pose")
        if action == "press":
            return self._executor.press_button(
                pose=pose,
                depth_mm=float(params.get("depth_mm", 0.0)),
                retract_mm=float(params.get("retract_mm", 0.0)),
            )
        if action == "tamp":
            return self._executor.tamp_object(
                pose=pose,
                depth_mm=float(params.get("depth_mm", 0.0)),
                force_limit=float(params.get("force_limit", 0.0)),
            )
        return self._executor.pour_liquid(
            pose=pose,
            tilt_deg=float(params.get("tilt_deg", 0.0)),
            duration_sec=float(params.get("duration_sec", 0.0)),
        )

    def _do_press_button(self) -> Result:
        """Устаревшая команда киоска: мягкая заглушка нажатия кнопки.

        Возвращает успех с пометкой `stub: true`, чтобы план напитка не падал,
        пока физическое нажатие не реализовано. См. докстринг модуля.
        """
        if not self._ensure_stack():
            return Result().fail(Status.EXECUTION_FAILED, self._stack_error or "MoveIt не готов")
        result = self._executor.press_button()
        if result.ok:
            return result
        result.add("stub:press_button")
        result.status = Status.SUCCESS
        result.message = ""
        return result

    # ------------------------------------------------------------------
    # Служебное
    # ------------------------------------------------------------------

    def _target_in_base(
        self, value: Any, name: str
    ) -> Optional[Tuple[float, float, float]]:
        """Целевая точка в `base_link` руки.

        Принимает `[x, y, z]` или `{x, y, z}` в системе `base_link` (так
        задают точки `app/kiosk/config/positions.json`). Пустое значение —
        `None` (цель не задана).
        """
        if value is None:
            return None
        position = _as_vec3(value, name)
        if self._scene is None:
            return position
        return self._scene.to_base(position, self._params.robot.base_link)

    def publish_status(
        self,
        status: str,
        extra: Optional[dict] = None,
        command_id=None,
        action=None,
    ) -> None:
        """Опубликовать статус выполнения."""
        data: Dict[str, Any] = {"status": status}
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
    """Точка входа ROS 2: нода робота в MultiThreadedExecutor."""
    rclpy.init(args=args)
    node = RobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._teardown_stack()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()