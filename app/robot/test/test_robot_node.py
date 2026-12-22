import json
import threading

import robot.robot_node as robot_node_module
from robot.robot_node import RobotNode


class FakeString:
    def __init__(self):
        self.data = ""


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(json.loads(msg.data))


class FakeLogger:
    def info(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


class FakeMoveItClient:
    def __init__(self):
        self.last_error = None
        self.last_error_code = None
        self.calls = []
        self.move_result = True
        self.home_result = True

    def move_to_pose(self, **kwargs):
        self.calls.append(("move_to_pose", kwargs))
        return self.move_result

    def home(self, timeout=30.0):
        self.calls.append(("home", {"timeout": timeout}))
        return self.home_result

    def close_gripper(self):
        self.calls.append(("close_gripper", {}))
        return True

    def open_gripper(self):
        self.calls.append(("open_gripper", {}))
        return True

    def press_button(self):
        self.calls.append(("press_button", {}))
        return True

    def wait_for_duration(self, seconds):
        self.calls.append(("wait_for_duration", {"seconds": seconds}))


def make_node(client=None):
    node = RobotNode.__new__(RobotNode)
    node.moveit_client = client or FakeMoveItClient()
    node.status_pub = FakePublisher()
    node.get_logger = lambda: FakeLogger()
    node._command_lock = threading.Lock()
    return node


def send(node, monkeypatch, command):
    monkeypatch.setattr(robot_node_module, "String", FakeString)
    msg = FakeString()
    msg.data = command if isinstance(command, str) else json.dumps(command)
    node.execute_order_callback(msg)
    return node.status_pub.messages[-1]


def test_move_to_success(monkeypatch):
    node = make_node()
    status = send(node, monkeypatch, {
        "id": 1,
        "action": "move_to",
        "params": {"x": 0.36, "y": 0.05, "z": -0.25},
    })

    assert status == {
        "status": "move_completed",
        "id": 1,
        "action": "move_to",
    }
    name, kwargs = node.moveit_client.calls[0]
    assert name == "move_to_pose"
    assert kwargs["x"] == 0.36
    assert kwargs["y"] == 0.05
    assert kwargs["z"] == -0.25
    assert kwargs["qx"] == 0.0
    assert kwargs["qw"] == 1.0
    assert kwargs["timeout"] == 30.0


def test_move_to_failure_reports_code_and_message(monkeypatch):
    client = FakeMoveItClient()
    client.move_result = False
    client.last_error_code = "UNREACHABLE"
    client.last_error = "IK не нашёл решение"
    node = make_node(client)

    status = send(node, monkeypatch, {
        "id": 2,
        "action": "move_to",
        "params": {"x": 1.0, "y": 1.0, "z": 1.0},
    })

    assert status["status"] == "move_failed"
    assert status["id"] == 2
    assert status["code"] == "UNREACHABLE"
    assert status["message"] == "IK не нашёл решение"


def test_home_success_and_failure(monkeypatch):
    node = make_node()
    status = send(node, monkeypatch, {"id": 3, "action": "home", "params": {}})
    assert status["status"] == "home_completed"
    assert node.moveit_client.calls[-1] == ("home", {"timeout": 30.0})

    node.moveit_client.home_result = False
    node.moveit_client.last_error = "сбой"
    node.moveit_client.last_error_code = "HARDWARE"
    status = send(node, monkeypatch, {"id": 4, "action": "home", "params": {}})
    assert status["status"] == "home_failed"
    assert status["message"] == "сбой"
    assert status["code"] == "HARDWARE"


def test_gripper_button_and_wait_statuses(monkeypatch):
    node = make_node()
    cases = [
        ("close_gripper", {}, "gripper_closed", "close_gripper"),
        ("open_gripper", {}, "gripper_opened", "open_gripper"),
        ("press_button", {}, "button_pressed", "press_button"),
        ("wait", {"seconds": 0.25}, "wait_completed", "wait_for_duration"),
    ]
    for index, (action, params, expected_status, expected_call) in enumerate(cases):
        status = send(node, monkeypatch, {
            "id": 10 + index,
            "action": action,
            "params": params,
        })
        assert status["status"] == expected_status
        assert status["action"] == action
        assert node.moveit_client.calls[-1][0] == expected_call


def test_unknown_command(monkeypatch):
    node = make_node()
    status = send(node, monkeypatch, {"id": 5, "action": "fly", "params": {}})
    assert status["status"] == "unknown_command"
    assert "fly" in status["message"]


def test_invalid_json_returns_error(monkeypatch):
    node = make_node()
    status = send(node, monkeypatch, "{not json")
    assert status["status"] == "error"
    assert "message" in status


def test_missing_params_returns_error(monkeypatch):
    node = make_node()
    status = send(node, monkeypatch, {"id": 6, "action": "move_to", "params": {}})
    assert status["status"] == "error"
    assert status["id"] == 6
