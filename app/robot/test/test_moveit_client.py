from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped

from robot.moveit_client import MoveItClient


def create_client():
    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    with patch("robot.moveit_client.pymoveit2.MoveIt2") as moveit2_cls:
        client = MoveItClient(node)
    return client, moveit2_cls, node


def test_init_passes_openarm_parameters():
    client, moveit2_cls, node = create_client()
    _, kwargs = moveit2_cls.call_args
    assert kwargs["node"] is node
    assert kwargs["group_name"] == "left_arm"
    assert kwargs["base_link_name"] == "openarm_left_base_link"
    assert kwargs["end_effector_name"] == "openarm_left_ee_base_link"
    assert kwargs["joint_names"] == [
        f"openarm_left_joint{i}" for i in range(1, 8)
    ]
    assert client.moveit2 is moveit2_cls.return_value


def test_move_to_pose_success():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_pose.return_value = True
    moveit2.wait_until_executed.return_value = True

    result = client.move_to_pose(0.36, 0.05, -0.25, timeout=12.0)

    assert result is True
    assert client.last_error is None
    moveit2.move_to_pose.assert_called_once()
    _, kwargs = moveit2.move_to_pose.call_args
    pose = kwargs["pose"]
    assert isinstance(pose, PoseStamped)
    assert pose.header.frame_id == "openarm_left_base_link"
    assert pose.pose.position.x == 0.36
    assert pose.pose.position.y == 0.05
    assert pose.pose.position.z == -0.25
    assert pose.pose.orientation.w == 1.0
    assert kwargs["timeout_sec"] == 12.0
    moveit2.wait_until_executed.assert_called_once_with(timeout_sec=12.0)


def test_move_to_pose_no_ik_is_unreachable():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_pose.return_value = False
    moveit2.get_last_execution_error_code.return_value = -31
    moveit2.last_failure = None

    result = client.move_to_pose(1.0, 1.0, 1.0)

    assert result is False
    assert client.last_error_code == "UNREACHABLE"
    assert client.last_error


def test_move_to_pose_collision():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_pose.return_value = False
    moveit2.get_last_execution_error_code.return_value = -11
    moveit2.last_failure = None

    result = client.move_to_pose(0.36, 0.05, -0.25)

    assert result is False
    assert client.last_error_code == "COLLISION"


def test_move_to_pose_execution_timeout():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_pose.return_value = True
    moveit2.wait_until_executed.return_value = False
    moveit2.get_last_execution_error_code.return_value = None
    moveit2.last_failure = None

    result = client.move_to_pose(0.36, 0.05, -0.25, timeout=1.0)

    assert result is False
    assert client.last_error_code == "TIMEOUT"


def test_move_to_joint_positions():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_configuration.return_value = True
    moveit2.wait_until_executed.return_value = True

    positions = [0.0, -0.5, 0.0, 1.0, 0.0, 0.3, 0.0]
    result = client.move_to_joint_positions(positions, timeout=5.0)

    assert result is True
    moveit2.move_to_configuration.assert_called_once_with(positions, timeout_sec=5.0)
    moveit2.wait_until_executed.assert_called_once_with(timeout_sec=5.0)


def test_home_moves_joints_to_zero():
    client, moveit2_cls, _ = create_client()
    moveit2 = moveit2_cls.return_value
    moveit2.move_to_configuration.return_value = True
    moveit2.wait_until_executed.return_value = True

    result = client.home(timeout=4.0)

    assert result is True
    moveit2.move_to_configuration.assert_called_once_with(
        [0.0] * 7, timeout_sec=4.0
    )


def test_gripper_and_button_are_mocked():
    client, _, node = create_client()

    assert client.close_gripper() is True
    assert client.open_gripper() is True
    assert client.press_button() is True
    assert node.get_logger.return_value.info.call_count == 3


def test_wait_for_duration():
    client, _, _ = create_client()
    with patch("robot.moveit_client.time.sleep") as sleep:
        client.wait_for_duration(0.5)
        sleep.assert_called_once_with(0.5)

        sleep.reset_mock()
        client.wait_for_duration(-1.0)
        sleep.assert_called_once_with(0.0)
