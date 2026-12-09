from pathlib import Path
from types import SimpleNamespace
import importlib.util

import pytest

from autoweld_bringup.control import (checked_result, load_robot_config,
                                       require_confirmation, service_name)


CONFIG = Path(__file__).resolve().parents[1] / "config/robot.yaml"


def test_robot_config_and_services():
    robot = load_robot_config(CONFIG)
    assert robot["ip"] == "192.168.5.1"
    assert service_name("disable", robot) == "/dobot_bringup_ros2/srv/DisableRobot"
    assert service_name("status", robot).endswith("/RobotMode")


@pytest.mark.parametrize("command,token", [("request-control", "REQUEST_CONTROL"),
                                          ("enable", "ENABLE_ROBOT"), ("disable", "DISABLE_ROBOT")])
def test_mutating_commands_need_explicit_confirmation(command, token):
    with pytest.raises(ValueError, match="no service called"):
        require_confirmation(command, "")
    require_confirmation(command, token)


def test_response_must_be_res_zero():
    assert checked_result(SimpleNamespace(res=0, robot_return="1"), "status") == "1"
    with pytest.raises(RuntimeError, match="NOT confirmed"):
        checked_result(SimpleNamespace(res=-1), "disable")
    with pytest.raises(RuntimeError, match="no service response"):
        checked_result(None, "disable")
    with pytest.raises(RuntimeError, match="no actual mode"):
        checked_result(SimpleNamespace(res=0, robot_return=""), "status")


def test_duplicate_robot_keys_rejected(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_text(CONFIG.read_text() + "\nrobot: {}\n")
    with pytest.raises(ValueError, match="duplicate robot config key"):
        load_robot_config(path)


def test_moveit_launch_uses_one_guarded_vendor_server(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    from launch import LaunchContext
    from launch_ros.actions import Node

    launch_file = Path(__file__).resolve().parents[1] / "launch/robot.launch.py"
    spec = importlib.util.spec_from_file_location("autoweld_robot_launch_test", launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations["mode"] = "moveit"
    context.launch_configurations["allow_trajectory_execution"] = "false"
    actions = module._launch(context)
    nodes = [action for action in actions if isinstance(action, Node)]
    assert len(nodes) == 1
    assert nodes[0].node_package == "autoweld_bringup"
    assert nodes[0].node_executable == "safe_action_move_server"


def test_guarded_server_handles_signal_shutdown_without_second_shutdown(monkeypatch):
    server_file = Path(__file__).resolve().parents[1] / "scripts/safe_action_move_server"
    # Extensionless executable needs an explicit source loader.
    from importlib.machinery import SourceFileLoader
    spec = importlib.util.spec_from_loader("safe_action_test", SourceFileLoader("safe_action_test", str(server_file)))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    events = []
    class FakeNode:
        def destroy_node(self):
            events.append("destroy")
    monkeypatch.setattr(module, "FollowJointTrajectoryServer", FakeNode)
    monkeypatch.setattr(module.rclpy, "init", lambda: events.append("init"))
    monkeypatch.setattr(module.rclpy, "spin", lambda node: (_ for _ in ()).throw(KeyboardInterrupt()))
    monkeypatch.setattr(module.rclpy, "try_shutdown", lambda: events.append("try_shutdown"))
    module.main()
    assert events == ["init", "destroy", "try_shutdown"]


def test_seam_stop_preserves_controller_fault():
    from importlib.machinery import SourceFileLoader
    from threading import Event

    path = Path(__file__).resolve().parents[1] / "scripts/safe_action_move_server"
    loader = SourceFileLoader("autoweld_stop_test", str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    calls = []
    def call(service, request, timeout):
        calls.append((service, type(request), timeout))
        return True
    node = SimpleNamespace(_cancel_flag=Event(), _srv_stop=object(), _call=call)
    module.SeamTrajectoryServer._do_stop(node)
    assert calls == [(node._srv_stop, module.Stop.Request, 3.0)]
    assert module.SeamTrajectoryServer._call_servoj(node, [0.0]*6, .1) is False
