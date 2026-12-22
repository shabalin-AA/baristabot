#!/usr/bin/env python3
"""Демонстрация захвата стакана (pick & lift) левой рукой OpenArm."""

import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, PoseStamped
from pymoveit2 import MoveIt2
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
import tf2_geometry_msgs  # noqa: F401 — нужно для transform PointStamped

# --- Настройки руки и сцен ---
ARM = "left"
JOINTS = [f"openarm_{ARM}_joint{i}" for i in range(1, 8)]
WORLD_FRAME = "world"
BASE_LINK = f"openarm_{ARM}_base_link"
EE_LINK = f"openarm_{ARM}_ee_base_link"
GROUP = f"{ARM}_arm"

# --- Настройки гриппера ---
GRIPPER_ACTION = f"/{ARM}_gripper_controller/follow_joint_trajectory"
GRIPPER_JOINT = f"openarm_{ARM}_finger_joint1"
GRIPPER_OPEN = 0.75     # широко раскрыть пальцы (~43°)
GRIPPER_CLOSED = 0.25   # сжать пальцы вокруг стакана (подберите по факту от 0.15 до 0.35)

# --- Координаты из MuJoCo XML (в системе WORLD_FRAME) ---
CUP_WORLD_POS = (0.40, 0.40, 0.45)
CUP_HEIGHT = 0.10
CUP_RADIUS = 0.04

TABLE_WORLD_POS = (0.45, 0.0, 0.36)
TABLE_SIZE = (0.82, 1.10, 0.08)

# --- Смещения и ориентация захвата (измерено в RViz) ---
TCP_OFFSET_X = 0.148   # расстояние от ee_base_link до центра стакана (0.400 - 0.252)
GRASP_Z_BIAS = 0.013   # лёгкий зазор над столом (-0.234 - (-0.247))
PRE_GRASP_DIST = 0.07  # отступ перед подходом к стакану (7 см)
LIFT_HEIGHT = 0.12     # высота подъёма над столом (12 см)
GRASP_QUAT = (0.0, -0.698, 0.0, 0.716)  # x, y, z, w


def transform_point(tf_buffer: Buffer, xyz: tuple, from_frame: str, to_frame: str) -> tuple:
    if from_frame == to_frame:
        return xyz
    pt = PointStamped()
    pt.header.frame_id = from_frame
    pt.point.x, pt.point.y, pt.point.z = map(float, xyz)
    transformed = tf_buffer.transform(
        pt, to_frame, timeout=rclpy.duration.Duration(seconds=2.0)
    )
    return (transformed.point.x, transformed.point.y, transformed.point.z)


def make_pose(frame_id: str, node: Node, pos: tuple, quat: tuple) -> PoseStamped:
    goal = PoseStamped()
    goal.header.frame_id = frame_id
    goal.header.stamp = node.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = pos
    (
        goal.pose.orientation.x,
        goal.pose.orientation.y,
        goal.pose.orientation.z,
        goal.pose.orientation.w,
    ) = quat
    return goal


def move_arm(
    moveit: MoveIt2, node: Node, pos: tuple, quat: tuple, label: str, cartesian: bool = False
) -> bool:
    goal = make_pose(BASE_LINK, node, pos, quat)
    ok = moveit.move_to_pose(pose=goal, cartesian=cartesian, timeout_sec=10.0)
    ok = ok and moveit.wait_until_executed(timeout_sec=20.0)
    if ok:
        print(f"  ✅ {label}: {[round(v, 3) for v in pos]}")
    else:
        print(f"  ❌ {label} не удалось (код: {moveit.get_last_execution_error_code()})")
    return ok


def main() -> int:
    rclpy.init()
    node = Node("barista_pick_demo")
    cb_group = ReentrantCallbackGroup()

    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    moveit = MoveIt2(
        node=node,
        joint_names=JOINTS,
        base_link_name=BASE_LINK,
        end_effector_name=EE_LINK,
        group_name=GROUP,
        callback_group=cb_group,
    )
    moveit.max_velocity = 0.3
    moveit.max_acceleration = 0.3

    gripper_client = ActionClient(
        node, FollowJointTrajectory, GRIPPER_ACTION, callback_group=cb_group
    )

    def set_gripper(pos: float, sec: float = 1.0) -> bool:
        if not gripper_client.wait_for_server(timeout_sec=3.0):
            print("  ❌ Контроллер гриппера не отвечает")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [float(pos)]
        point.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        goal.trajectory.points = [point]

        send_future = gripper_client.send_goal_async(goal)
        while not send_future.done():
            time.sleep(0.05)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            print("  ❌ Гриппер отклонил команду")
            return False
        res_future = goal_handle.get_result_async()
        while not res_future.done():
            time.sleep(0.05)
        print(f"  ✅ Гриппер -> {pos:.3f} м")
        return True

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    try:
        print("⏳ Жду joint_states и TF...")
        if not moveit.wait_for_joint_state(timeout_sec=15.0):
            print("❌ Нет /joint_states")
            return 1
        time.sleep(1.0)

        # 1. Перевод координат стола и стакана в систему левой руки
        cup_pos = transform_point(tf_buffer, CUP_WORLD_POS, WORLD_FRAME, BASE_LINK)
        table_pos = transform_point(tf_buffer, TABLE_WORLD_POS, WORLD_FRAME, BASE_LINK)
        print(f"📍 Стакан в {BASE_LINK}: {[round(v, 3) for v in cup_pos]}")

        # 2. Обновляем сцену планирования MoveIt
        moveit.remove_collision_object("cup")
        moveit.remove_collision_object("table")
        time.sleep(0.2)

        moveit.add_collision_box(
            id="table",
            size=TABLE_SIZE,
            position=table_pos,
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id=BASE_LINK,
        )
        moveit.add_collision_cylinder(
            id="cup",
            height=CUP_HEIGHT,
            radius=CUP_RADIUS,
            position=cup_pos,
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id=BASE_LINK,
        )
        time.sleep(0.5)

        # Рассчитываем точки траектории
        cx, cy, cz = cup_pos
        grasp_pos = (cx - TCP_OFFSET_X, cy, cz + GRASP_Z_BIAS)
        pre_grasp_pos = (cx - TCP_OFFSET_X - PRE_GRASP_DIST, cy, cz + GRASP_Z_BIAS)
        lift_pos = (cx - TCP_OFFSET_X, cy, cz + GRASP_Z_BIAS + LIFT_HEIGHT)

        # 3. Открываем пальцы
        print("\n🖐 Шаг 1: Открываю гриппер")
        set_gripper(GRIPPER_OPEN)

        # 4. Подходим к стакану спереди-сбоку (pre-grasp)
        print("\n🚀 Шаг 2: Подход (pre-grasp)")
        if not move_arm(moveit, node, pre_grasp_pos, GRASP_QUAT, "pre-grasp"):
            return 1

        # 5. Наезжаем на стакан прямолинейно (grasp)
        print("\n🎯 Шаг 3: Наведение на стакан (grasp)")
        if not move_arm(moveit, node, grasp_pos, GRASP_QUAT, "grasp", cartesian=True):
            return 1

        # 6. Прикрепляем стакан в MoveIt и сжимаем пальцы
        print("\n✊ Шаг 4: Захват стакана")
        moveit.attach_collision_object(
            id="cup",
            link_name=EE_LINK,
            touch_links=[
                EE_LINK,
                f"openarm_{ARM}_hand",
                f"openarm_{ARM}_left_finger",
                f"openarm_{ARM}_right_finger",
            ],
        )
        set_gripper(GRIPPER_CLOSED)
        time.sleep(0.5)

        # 7. Поднимаем стакан над столом
        print("\n⬆️ Шаг 5: Подъём над столом")
        if not move_arm(moveit, node, lift_pos, GRASP_QUAT, "lift", cartesian=True):
            return 1

        print("\n🎉 Готово! Стакан захвачен и поднят над столом.")
    finally:
        moveit.destroy()
        executor.shutdown()
        thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

