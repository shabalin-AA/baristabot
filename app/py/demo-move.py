#!/usr/bin/env python3
"""Демонстрация движения левой руки OpenArm через MoveIt 2 (pymoveit2).

Запуск:
    ./setup.sh                  # в одном терминале (move_group + контроллеры)
    python3 demo-move.py [команда]   # в другом терминале того же distrobox

Команды (по умолчанию -- все по очереди):
    home    -- все суставы в нули (проверка связки планировщик -> контроллер)
    pose    -- плановая точка кисти в системе openarm_left_base_link
    joint   -- движение в целевые позиции суставов

Важно: pymoveit2 не крутит node сам, поэтому executor запускается в отдельном
потоке. Без этого подписка на /joint_states и ответы action-серверов не
обрабатываются, и скрипт просто зависает, не двигая руку.
"""

import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from pymoveit2 import MoveIt2

ARM = "left"
JOINTS = [f"openarm_{ARM}_joint{i}" for i in range(1, 8)]
BASE_LINK = f"openarm_{ARM}_base_link"
EE_LINK = f"openarm_{ARM}_ee_base_link"
GROUP = f"{ARM}_arm"

# Целевая точка кисти в системе BASE_LINK.
# В home кисть висит примерно в (0.0, 0.123, -0.436): смещение по Y задано
# самой кинематикой руки. Цель берём в пределах досягаемости рядом с home,
# иначе IK/планировщик не найдут решение и движение не состоится.
TARGET_POSITION = (0.0, 0.123, -0.35)
TARGET_QUAT = (0.0, 0.0, 0.0, 1.0)  # x, y, z, w

# Целевые позиции суставов (рад) для команды joint.
TARGET_JOINTS = [0.0, -0.5, 0.0, 1.0, 0.0, 0.3, 0.0]


def report(moveit: MoveIt2, ok: bool, label: str) -> bool:
    if ok:
        print(f"  ✅ {label}")
        return True
    failure = moveit.last_failure
    if callable(failure):
        failure = failure()
    print(f"  ❌ {label}: {failure or 'неизвестная ошибка'}")
    print(f"     код ошибки: {moveit.get_last_execution_error_code()}")
    return False


def main() -> int:
    commands = sys.argv[1:] or ["home", "pose", "joint"]

    rclpy.init()
    node = Node("barista_move")
    callback_group = ReentrantCallbackGroup()

    moveit = MoveIt2(
        node=node,
        joint_names=JOINTS,
        base_link_name=BASE_LINK,
        end_effector_name=EE_LINK,
        group_name=GROUP,
        callback_group=callback_group,
    )

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    try:
        print("⏳ Жду joint_states и move_group...")
        if not moveit.wait_for_joint_state(timeout_sec=15.0):
            print("❌ Нет данных /joint_states: проверь setup.sh и статус "
                  "joint_state_broadcaster.")
            return 1

        for command in commands:
            print(f"\n🎯 {command}")
            if command == "home":
                ok = moveit.move_to_configuration(
                    [0.0] * len(JOINTS), timeout_sec=10.0)
                ok = ok and moveit.wait_until_executed(timeout_sec=30.0)
                report(moveit, ok, "вернуться в home")
            elif command == "pose":
                goal = PoseStamped()
                goal.header.frame_id = BASE_LINK
                goal.header.stamp = node.get_clock().now().to_msg()
                goal.pose.position.x, goal.pose.position.y, \
                    goal.pose.position.z = TARGET_POSITION
                (goal.pose.orientation.x, goal.pose.orientation.y,
                 goal.pose.orientation.z,
                 goal.pose.orientation.w) = TARGET_QUAT
                ok = moveit.move_to_pose(pose=goal, timeout_sec=10.0)
                ok = ok and moveit.wait_until_executed(timeout_sec=30.0)
                report(moveit, ok, f"кисть в {TARGET_POSITION}")
            elif command == "joint":
                ok = moveit.move_to_configuration(
                    TARGET_JOINTS, timeout_sec=10.0)
                ok = ok and moveit.wait_until_executed(timeout_sec=30.0)
                report(moveit, ok, f"суставы в {TARGET_JOINTS}")
            else:
                print(f"  ⚠️ неизвестная команда: {command}")
            time.sleep(0.5)
    finally:
        moveit.destroy()
        executor.shutdown()
        executor_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())