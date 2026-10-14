"""Offline-testable safety and response checks for explicit DOBOT commands."""

from pathlib import Path
import ipaddress
import yaml


class _UniqueLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if key in result:
            raise ValueError(f"duplicate robot config key: {key}")
        result[key] = loader.construct_object(value_node)
    return result


_UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


COMMANDS = {
    "status": ("RobotMode", None),
    "request-control": ("RequestControl", "REQUEST_CONTROL"),
    "enable": ("EnableRobot", "ENABLE_ROBOT"),
    "disable": ("DisableRobot", "DISABLE_ROBOT"),
}


def load_robot_config(path):
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueLoader)
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ValueError("unsupported robot config schema")
    robot = data.get("robot")
    if not isinstance(robot, dict) or robot.get("model") != "CR5A" or robot.get("controller") != "CC262" or robot.get("vendor_robot_type") != "cr5":
        raise ValueError("unexpected robot identity")
    if not isinstance(robot.get("ip"), str) or str(ipaddress.ip_address(robot["ip"])) != robot["ip"]:
        raise ValueError("invalid robot IP")
    if robot.get("service_prefix") != "/dobot_bringup_ros2/srv":
        raise ValueError("unexpected DOBOT service prefix")
    return robot


def service_name(command, robot):
    if command not in COMMANDS:
        raise ValueError("unknown robot command")
    return robot["service_prefix"] + "/" + COMMANDS[command][0]


def require_confirmation(command, confirmation):
    if command not in COMMANDS:
        raise ValueError("unknown robot command")
    expected = COMMANDS[command][1]
    if expected is not None and confirmation != expected:
        raise ValueError(f"{command} requires --confirm {expected}; no service called")


def checked_result(response, command):
    if response is None:
        raise RuntimeError(f"{command}: no service response")
    if response.res != 0:
        raise RuntimeError(f"{command}: DOBOT returned res={response.res}; operation NOT confirmed")
    result = getattr(response, "robot_return", None)
    if command == "status" and (not isinstance(result, str) or not result.strip()):
        raise RuntimeError("status: RobotMode returned no actual mode")
    return result
