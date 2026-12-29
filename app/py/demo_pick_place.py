#!/usr/bin/env python3
"""Демо Pick & Place на модульном пайплайне захвата (OpenArm v2, MuJoCo).

Проверяет критерии приёмки из `app/py/spec-grasp-planner.md`:
  * стол и стакан добавляются в `PlanningScene` MoveIt в системе координат
    `openarm_left_base_link` (геометрия берётся из `config/grasp_params.yaml`);
  * боковой захват находится автоматически, без жёсткой привязки к подходу
    строго вдоль оси X;
  * выполняется цепочка `открытие -> pre_grasp -> линейный grasp ->
    прикрепление и сжатие -> линейный подъём`;
  * в консоль выводится выбранное направление подхода, результаты проверки IK
    и коды ошибок MoveIt при сбое.

Запуск (из distrobox ros2-humble, из корня проекта):
    ./scripts/demo-pick-place.sh
"""

from __future__ import annotations

import argparse
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from grasp_config import load_params
from grasp_generator import SIDE_GRASP, TOP_GRASP, ObjectSpec
from pick_place_executor import build_executor

CUP_ID = "cup"
TABLE_ID = "table"


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Демо захвата стакана модульным генератором поз"
    )
    parser.add_argument(
        "--arm",
        choices=("left", "right"),
        default=None,
        help="Рука пайплайна (по умолчанию robot.arm из конфига)",
    )
    parser.add_argument(
        "--config",
        default=None,
        help="Путь к config/grasp_params.yaml (по умолчанию из корня проекта)",
    )
    parser.add_argument(
        "--mode",
        choices=(SIDE_GRASP, TOP_GRASP),
        default=SIDE_GRASP,
        help="Режим захвата: side (боковой) или top (сверху)",
    )
    parser.add_argument(
        "--markers",
        action="store_true",
        help="Публиковать MarkerArray кандидатов в RViz",
    )
    parser.add_argument(
        "--no-ik-check",
        action="store_true",
        help="Не проверять IK кандидатов заранее (не рекомендуется)",
    )
    parser.add_argument(
        "--release",
        action="store_true",
        help="После подъёма отпустить объект на месте",
    )
    parser.add_argument(
        "--place",
        action="store_true",
        help="Поставить объект в точку scene.<id>.place из конфига",
    )
    parser.add_argument(
        "--place-at",
        default=None,
        help="Точка постановки в world, override из конфига: x,y,z",
    )
    parser.add_argument(
        "--no-reset",
        action="store_true",
        help="Не возвращать объект в исходную точку симуляции перед стартом",
    )
    return parser.parse_args(argv)


def build_object_spec(
    args: argparse.Namespace, params, cup_position, scene
) -> ObjectSpec:
    """Описать стакан для генератора по данным сцены из конфига."""
    config = params.scene[CUP_ID]
    height, radius = config.size
    place_target = None
    if args.place:
        place_target = place_target_for(args, params, scene)
    return ObjectSpec(
        id=CUP_ID,
        mode=args.mode,
        center=cup_position,
        height=height,
        radius=radius,
        place_target=place_target,
    )


def place_target_for(args: argparse.Namespace, params, scene):
    """Точка постановки в `base_link`: из --place-at или scene.<id>.place."""
    if args.place_at:
        try:
            values = tuple(float(value) for value in args.place_at.split(","))
        except ValueError as err:
            raise SystemExit(f"--place-at должен быть x,y,z: {err}") from err
        if len(values) != 3:
            raise SystemExit("--place-at должен содержать ровно три числа x,y,z")
        frame = params.scene[CUP_ID].frame
    else:
        config = params.scene[CUP_ID]
        if config.place is None:
            raise SystemExit(
                f"В конфиге у scene.{CUP_ID} нет поля place; "
                f"задай его или используй --place-at x,y,z"
            )
        values = config.place
        frame = config.frame
    return scene.to_base(values, frame)


def main(argv=None) -> int:
    args = parse_args(argv)
    params = load_params(args.config, arm=args.arm)
    if args.markers:
        # dataclass frozen, но поле не слот-защищено — включаем отладку явно.
        object.__setattr__(params.debug, "markers_enabled", True)

    rclpy.init()
    node = Node("barista_pick_place_demo")
    callback_group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    moveit = None
    exit_code = 0
    try:
        print(f"⏳ Инициализация ({params.robot.arm} arm, режим {args.mode})...")
        moveit, scene, generator, gripper, pick = build_executor(
            node, params, callback_group=callback_group
        )

        if not moveit.wait_for_joint_state(timeout_sec=15.0):
            print("❌ Нет /joint_states — MoveIt не запущен?")
            return 1
        # Даем подписке генератора получить состояние руки: без robot_state
        # сервис compute_ik отвечает NO_IK_SOLUTION.
        time.sleep(0.3)
        if not scene.wait_for_tf(timeout_sec=10.0):
            print(f"❌ Нет TF {params.robot.world_frame} -> {params.robot.base_link}")
            return 1

        # 1. Сцена: стол и стакан в planning scene.
        print("\n🧱 Шаг 0: загрузка сцены в PlanningScene")
        scene.add_from_config(TABLE_ID)
        cup_position = scene.add_from_config(CUP_ID)
        print(f"  стол: {TABLE_ID}, стакан: {CUP_ID} в {params.robot.base_link}")
        print(f"  стакан в base_link: {[round(v, 3) for v in cup_position]}")
        if not args.no_reset:
            # Симулятор помнит, куда стакан поставил предыдущий прогон; без
            # этого шага захват уходит в пустое место.
            if pick.reset_scene_object(CUP_ID):
                print(f"  симуляция: {CUP_ID} возвращён в исходную точку")

        # 2. Захват: генератор поз + исполнитель.
        print("\n🤏 Шаг 1: захват стакана")
        object_spec = build_object_spec(args, params, cup_position, scene)
        result = pick.pick_object(object_spec)
        if not result.ok:
            print(f"  ❌ {result.status.value}: {result.message}")
            if result.error_code is not None:
                print(f"     код ошибки MoveIt: {result.error_code}")
            exit_code = 1
            return exit_code

        print(f"  ✅ Захвачено: {', '.join(result.steps)}")

        # 3. Опциональная постановка на место.
        if args.place:
            place_target = place_target_for(args, params, scene)
            print(f"\n📤 Шаг 2: постановка стакана")
            print(f"  цель в base_link: {[round(v, 3) for v in place_target]}")
            print(
                "  цель в world: "
                f"{[round(v, 3) for v in scene.to_world(place_target)]}"
            )
            placed = pick.place_object(place_target, CUP_ID)
            if not placed.ok:
                print(f"  ❌ {placed.status.value}: {placed.message}")
                if placed.error_code is not None:
                    print(f"     код ошибки MoveIt: {placed.error_code}")
                exit_code = 1
            else:
                print(f"  ✅ Поставлено: {', '.join(placed.steps)}")
        elif args.release:
            print("\n📥 Шаг 2: отпускание объекта")
            release = pick.release_object(CUP_ID)
            print(f"  {'✅' if release.ok else '❌'} {', '.join(release.steps)}")
            if not release.ok:
                exit_code = 1

        print("\n🎉 Демо завершено успешно." if exit_code == 0 else "\n⚠️ Демо завершилось с ошибкой.")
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