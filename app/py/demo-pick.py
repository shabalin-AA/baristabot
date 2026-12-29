#!/usr/bin/env python3
"""Демонстрация захвата стакана (pick & lift) левой рукой OpenArm.

Скрипт-обёртка над модульным пайплайном захвата (`grasp_config`,
`scene_manager`, `grasp_generator`, `pick_place_executor`). Все константы,
расчёт точек траектории и проверка IK вынесены в модули; здесь осталась
только последовательность демонстрации и формат вывода диагностики.

Запуск (из distrobox ros2-humble, из корня проекта):
    ./scripts/demo-pick.sh
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from grasp_config import load_params
from grasp_generator import SIDE_GRASP, ObjectSpec
from pick_place_executor import build_executor

CUP_ID = "cup"
TABLE_ID = "table"


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Захват стакана модульным генератором поз (pick & lift)"
    )
    parser.add_argument(
        "--arm",
        choices=("left", "right"),
        default="left",
        help="Рука пайплайна (по умолчанию left)",
    )
    parser.add_argument(
        "--config",
        default=None,
        help="Путь к config/grasp_params.yaml (по умолчанию из корня проекта)",
    )
    parser.add_argument(
        "--markers",
        action="store_true",
        help="Публиковать MarkerArray кандидатов в RViz",
    )
    parser.add_argument(
        "--release",
        action="store_true",
        help="После подъёма отпустить объект на месте",
    )
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    params = load_params(args.config, arm=args.arm)
    if args.markers:
        object.__setattr__(params.debug, "markers_enabled", True)

    rclpy.init()
    node = Node("barista_pick_demo")
    callback_group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    moveit = None
    exit_code = 0
    try:
        print(f"⏳ Инициализация ({params.robot.arm} arm)...")
        moveit, scene, generator, gripper, pick = build_executor(
            node, params, callback_group=callback_group
        )

        print("⏳ Жду joint_states и TF...")
        if not moveit.wait_for_joint_state(timeout_sec=15.0):
            print("❌ Нет /joint_states")
            return 1
        # Даем подписке генератора получить состояние руки: без robot_state
        # сервис compute_ik отвечает NO_IK_SOLUTION.
        time.sleep(0.3)
        if not scene.wait_for_tf(timeout_sec=10.0):
            print(f"❌ Нет TF {params.robot.world_frame} -> {params.robot.base_link}")
            return 1

        # 1. Сцена: стол и стакан в planning scene.
        print("\n🧱 Сцена")
        scene.add_from_config(TABLE_ID)
        cup_position = scene.add_from_config(CUP_ID)
        print(f"📍 Стакан в {params.robot.base_link}: {[round(v, 3) for v in cup_position]}")

        # 2. Захват: генератор поз + исполнитель.
        print("\n🤏 Захват стакана")
        scene_config = params.scene[CUP_ID]
        height, radius = scene_config.size
        object_spec = ObjectSpec(
            id=CUP_ID,
            mode=SIDE_GRASP,
            center=cup_position,
            height=height,
            radius=radius,
        )
        result = pick.pick_object(object_spec)
        if not result.ok:
            print(f"  ❌ {result.status.value}: {result.message}")
            if result.error_code is not None:
                print(f"     код ошибки MoveIt: {result.error_code}")
            return 1
        print(f"  ✅ Шаги: {', '.join(result.steps)}")

        # 3. Опциональная постановка на место.
        if args.release:
            print("\n📥 Отпускание объекта")
            release = pick.release_object(CUP_ID)
            print(f"  {'✅' if release.ok else '❌'} {', '.join(release.steps)}")
            if not release.ok:
                exit_code = 1

        print("\n🎉 Готово! Стакан захвачен и поднят над столом.")
        return exit_code
    finally:
        if moveit is not None:
            moveit.destroy()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())