#!/usr/bin/env python3
"""Запуск OpenArm v2.0 (bimanual) в MuJoCo с ros2_control и MoveIt 2."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

ROOT = Path(__file__).resolve().parents[1]
HARDWARE_CONFIG_TEMPLATE = ROOT / "config" / "mujoco_hardware.yaml"
MJCF = ROOT / "src" / "openarm_mujoco" / "v2" / "pedestal" / "pedestal.xml"
VERSION = "openarm_v2.0"
PRESET = "v2/default_bimanual"


def prepare_hardware_config(headless):
    config = yaml.safe_load(HARDWARE_CONFIG_TEMPLATE.read_text())
    params = config["systems"]["MujocoSystem"]["params"]
    params["mujoco_model"] = str(MJCF)
    params["headless"] = "true" if headless else "false"
    tmp = Path(tempfile.mkdtemp(prefix="openarm-mujoco-")) / "hardware.yaml"
    tmp.write_text(yaml.safe_dump(config))
    return tmp


def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration("headless").perform(context) == "true"
    hw_config = prepare_hardware_config(headless)

    from moveit_configs_utils import MoveItConfigsBuilder

    description_package = Path(get_package_share_directory("openarm_description"))
    entry = description_package / "urdf" / "openarm.urdf.xacro"
    mappings = {
        "robot_preset": PRESET,
        "ros2_control": "true",
        "use_fake_hardware": "false",
        "hardware_config": str(hw_config),
    }
    moveit = (
        MoveItConfigsBuilder("openarm", package_name="openarm_bimanual_moveit_config")
        .robot_description(file_path=str(entry), mappings=mappings)
        .robot_description_semantic(file_path=f"config/{VERSION}/openarm_bimanual.srdf")
        .robot_description_kinematics(file_path=f"config/{VERSION}/kinematics.yaml")
        .joint_limits(file_path=f"config/{VERSION}/joint_limits.yaml")
        .trajectory_execution(file_path=f"config/{VERSION}/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    description = moveit.robot_description["robot_description"]

    moveit_package = Path(get_package_share_directory("openarm_bimanual_moveit_config"))
    moveit_params = moveit.to_dict()
    limits = yaml.safe_load(
        (moveit_package / f"config/{VERSION}/pilz_cartesian_limits.yaml").read_text()
    )
    moveit_params.setdefault("robot_description_planning", {}).update(limits)
    moveit_params["use_sim_time"] = True

    bringup_share = Path(get_package_share_directory("openarm_bringup"))
    controllers_file = (
        bringup_share / "config" / "controllers" / "openarm_bimanual_moveit_controllers.yaml"
    )

    manager_name = "/controller_manager"
    controller_names = [
        "joint_state_broadcaster",
        "left_joint_trajectory_controller",
        "right_joint_trajectory_controller",
        "left_gripper_controller",
        "right_gripper_controller",
    ]

    control_node = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        output="both",
        emulate_tty=True,
        parameters=[
            {"robot_description": description, "use_sim_time": True},
            str(controllers_file),
        ],
        remappings=[("~/robot_description", "/robot_description")],
    )
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=controller_names
        + [
            "-c",
            manager_name,
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
        ],
        output="both",
    )

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": description, "use_sim_time": True}],
        ),
        control_node,
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_params],
        ),
        # Spawner запускается после старта ros2_control_node: фиксированная
        # задержка TimerAction не гарантировала готовность /controller_manager
        # и приводила к timeout на load_controller.
        RegisterEventHandler(
            OnProcessStart(
                target_action=control_node,
                on_start=[spawner],
            )
        ),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Запуск MuJoCo без окна",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
