#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from pymoveit2 import MoveIt2, GripperInterface
from geometry_msgs.msg import PoseStamped

class PickPlaceOpenArm(Node):
    def __init__(self):
        super().__init__('pick_place_openarm')
        
        # Инициализация интерфейса манипулятора (замените на имена вашего OpenArm)
        self.arm = MoveIt2(
            node=self,
            joint_names=['openarm_joint1', 'openarm_joint2', 'openarm_joint3',
                         'openarm_joint4', 'openarm_joint5', 'openarm_joint6'],
            base_link_name='base_link',
            end_effector_name='gripper_link',
            group_name='left_arm',  # или 'right_arm', проверьте в SRDF
        )
        
        # Инициализация интерфейса захвата
        self.gripper = GripperInterface(
            node=self,
            open_position=0.04,    # ширина раскрытия захвата
            close_position=0.0,    # ширина закрытия захвата
            joint_names=['gripper_joint'],
        )

    def move_to_pose(self, x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
        """Перемещение манипулятора в целевую позу"""
        self.arm.move_to_pose(
            position=[x, y, z],
            quat_xyzw=[qx, qy, qz, qw],
            cartesian=False,  # False = планирование в пространстве суставов, True = декартово пространство
        )
        self.arm.wait_until_executed()

    def execute(self):
        # 1. Перемещение в позицию над объектом
        self.get_logger().info('Moving above pick pose...')
        self.move_to_pose(0.3, 0.0, 0.15)
        
        # 2. Опускание к объекту (можно использовать декартово прямолинейное движение)
        self.get_logger().info('Descending to pick...')
        self.arm.move_to_pose(
            position=[0.3, 0.0, 0.05],
            quat_xyzw=[0.0, 0.707, 0.0, 0.707],  # ориентация вниз
            cartesian=True,
        )
        self.arm.wait_until_executed()
        
        # 3. Закрытие захвата
        self.get_logger().info('Closing gripper...')
        self.gripper.close()
        self.gripper.wait_until_executed()
        
        # 4. Подъём
        self.get_logger().info('Lifting...')
        self.arm.move_to_pose(
            position=[0.3, 0.0, 0.15],
            quat_xyzw=[0.0, 0.707, 0.0, 0.707],
            cartesian=True,
        )
        self.arm.wait_until_executed()
        
        # 5. Перемещение в позицию размещения
        self.get_logger().info('Moving to place pose...')
        self.move_to_pose(0.3, -0.2, 0.15)
        
        # 6. Опускание и отпускание
        self.arm.move_to_pose(
            position=[0.3, -0.2, 0.05],
            quat_xyzw=[0.0, 0.707, 0.0, 0.707],
            cartesian=True,
        )
        self.arm.wait_until_executed()
        
        self.gripper.open()
        self.gripper.wait_until_executed()
        
        self.get_logger().info('Pick and place complete!')

def main():
    rclpy.init()
    node = PickPlaceOpenArm()
    node.execute()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
