"""Read-only DOBOT GetPose adapter. Never calls control or motion services."""

import re
import time


def parse_robot_return(value):
    match = re.search(r"\{([^{}]+)\}", value)
    if match is None:
        raise ValueError(f"GetPose did not contain a six-value brace list: {value}")
    parts = [float(part.strip()) for part in match.group(1).split(",")]
    from .hand_eye import numbers
    return numbers(parts, 6, "GetPose(user=0,tool=0)")


def get_tool0_pose():
    import rclpy
    from rclpy.node import Node
    from dobot_msgs_v4.srv import GetPose

    rclpy.init()
    node = Node("autoweld_handeye_pose_reader")
    try:
        client = node.create_client(GetPose, "/dobot_bringup_ros2/srv/GetPose")
        if not client.wait_for_service(timeout_sec=3.0):
            raise TimeoutError("DOBOT GetPose service unavailable")
        request = GetPose.Request()
        request.user = 0
        request.tool = 0
        for attempt in range(3):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done() or future.exception() is not None:
                raise TimeoutError("DOBOT GetPose timed out")
            response = future.result()
            if response is None or response.res != 0:
                raise RuntimeError(f"DOBOT GetPose failed: {response.res if response else 'no response'}")
            if response.robot_return.strip():
                return parse_robot_return(response.robot_return)
            if attempt < 2:
                time.sleep(0.3)
        raise RuntimeError("DOBOT GetPose returned an empty pose in three read-only attempts")
    finally:
        node.destroy_node()
        rclpy.shutdown()
