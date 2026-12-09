"""Adapter for the installed vendor ROS2 services. Import only on explicit live use."""

import rclpy
from rclpy.node import Node

from mecheye_ros_interface.srv import (
    DeviceInfo, GetCurrentUserSet, SetCurrentUserSet, GetEnumParameter,
    SetEnumParameter, GetFloatParameter, SetFloatParameter,
    GetFloatArrayParameter, SetFloatArrayParameter, SaveAllSettingsToUserSets,
)


class RosBackend:
    def __init__(self):
        rclpy.init()
        self.node = Node("autoweld_camera_profile_client")
        self.clients = {}

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def _call(self, endpoint, service_type, **fields):
        if endpoint not in self.clients:
            self.clients[endpoint] = self.node.create_client(service_type, "/" + endpoint)
        client = self.clients[endpoint]
        if not client.wait_for_service(timeout_sec=3.0):
            raise TimeoutError(f"camera service /{endpoint} unavailable; start vendor node explicitly")
        request = service_type.Request()
        for key, value in fields.items():
            setattr(request, key, value)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        if not future.done() or future.exception() is not None:
            raise TimeoutError(f"camera service /{endpoint} timed out or failed")
        response = future.result()
        if response is None:
            raise RuntimeError(f"camera service /{endpoint} returned no response")
        if hasattr(response, "error_code") and response.error_code != 0:
            raise RuntimeError(f"camera service /{endpoint}: {response.error_code} {response.error_description}")
        return response

    def identity(self):
        response = self._call("device_info", DeviceInfo)
        if not response.serial_number:
            raise RuntimeError("device_info did not return a serial number")
        return {"model": response.model, "serial": response.serial_number, "ip": response.ip_address,
                "firmware": response.firmware_version, "hardware": response.hardware_version}

    def get_user_set(self):
        value = self._call("get_current_user_set", GetCurrentUserSet).value
        if not value:
            raise RuntimeError("current UserSet unavailable")
        return value

    def set_user_set(self, value):
        self._call("set_current_user_set", SetCurrentUserSet, value=value)

    def get_mode(self):
        value = self._call("get_enum_parameter", GetEnumParameter, name="Scan2DExposureMode").value
        if value not in ("Timed", "Auto", "HDR", "Flash"):
            raise RuntimeError(f"invalid exposure mode readback: {value}")
        return value

    def get_parameter(self, name, kind):
        if kind == "float_array":
            value = list(self._call("get_float_array_parameter", GetFloatArrayParameter, name=name).array)
            if not value:
                raise RuntimeError(f"{name} unavailable or unsupported (empty vendor readback)")
            return value
        service = GetEnumParameter if kind == "enum" else GetFloatParameter
        endpoint = "get_enum_parameter" if kind == "enum" else "get_float_parameter"
        value = self._call(endpoint, service, name=name).value
        # Vendor Get* services omit error_code. Its C++ callback leaves an
        # unsuccessful float read at -1 and an enum read at empty string.
        if (kind == "enum" and not value) or (kind == "float" and value == -1):
            raise RuntimeError(f"{name} unavailable or unsupported (vendor read sentinel)")
        return value

    def set_parameter(self, name, kind, value):
        if kind == "float_array":
            self._call("set_float_array_parameter", SetFloatArrayParameter, name=name, array=value)
            return
        service = SetEnumParameter if kind == "enum" else SetFloatParameter
        endpoint = "set_enum_parameter" if kind == "enum" else "set_float_parameter"
        self._call(endpoint, service, name=name, value=value)

    def set_mode(self, value):
        self._call("set_enum_parameter", SetEnumParameter, name="Scan2DExposureMode", value=value)

    def get_exposure_ms(self):
        return self._call("get_float_parameter", GetFloatParameter, name="Scan2DExposureTime").value

    def set_exposure_ms(self, value):
        self._call("set_float_parameter", SetFloatParameter, name="Scan2DExposureTime", value=value)

    def save_to_device(self):
        self._call("save_all_settings_to_user_sets", SaveAllSettingsToUserSets)
