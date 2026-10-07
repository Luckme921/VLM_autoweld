"""Convert verified Dobot Tool0 -> Tool2 fixed-XYZ Euler data without hardware I/O."""

import math
from pathlib import Path

import yaml


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if key in result:
            raise ValueError(f"duplicate YAML key: {key}")
        result[key] = loader.construct_object(value_node)
    return result


_UniqueKeyLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_calibration(path):
    with Path(path).open(encoding="utf-8") as stream:
        config = yaml.load(stream, Loader=_UniqueKeyLoader)
    if not isinstance(config, dict) or type(config.get("schema_version")) is not int or config["schema_version"] != 1:
        raise ValueError("unsupported calibration schema_version")
    return config


def _vector3(value, name):
    if not isinstance(value, list) or len(value) != 3 or any(
        type(v) not in (int, float) or not math.isfinite(v) for v in value
    ):
        raise ValueError(f"{name} must contain three finite numbers")
    return [float(v) for v in value]


def tcp_transform(config):
    """Return T_Tool0_Tool2; Link6 is only its nominal model parent."""
    frames = config.get("frames")
    tcp = config.get("welding_tcp")
    if not isinstance(frames, dict) or not isinstance(tcp, dict):
        raise ValueError("missing frames or welding_tcp section")
    if frames.get("moveit_tip") != "Link6" or frames.get("physical_flange") != "Tool0":
        raise ValueError("unexpected MoveIt/physical flange frame")
    if frames.get("model_flange_alignment") != "nominal":
        raise ValueError("Link6/Tool0 model alignment must be marked nominal")
    if frames.get("welding_tcp") != "welding_tcp":
        raise ValueError("unexpected welding_tcp frame")
    if tcp.get("status") != "measured_raw" or tcp.get("vendor_reference_frame") != "Tool0":
        raise ValueError("TCP is not a measured Tool0-relative calibration")
    if tcp.get("vendor_orientation_convention") != "fixed_xyz_euler_deg":
        raise ValueError("unverified TCP orientation convention")

    xyz_mm = _vector3(tcp.get("vendor_translation_mm"), "vendor_translation_mm")
    rx, ry, rz = map(math.radians, _vector3(tcp.get("vendor_rx_ry_rz_deg"), "vendor_rx_ry_rz_deg"))
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    rotation = [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]
    # q = qz * qy * qx; ROS geometry_msgs order is x,y,z,w.
    cr, sr = math.cos(rx / 2), math.sin(rx / 2)
    cp, sp = math.cos(ry / 2), math.sin(ry / 2)
    cyh, syh = math.cos(rz / 2), math.sin(rz / 2)
    quaternion_xyzw = [
        sr * cp * cyh - cr * sp * syh,
        cr * sp * cyh + sr * cp * syh,
        cr * cp * syh - sr * sp * cyh,
        cr * cp * cyh + sr * sp * syh,
    ]
    translation_m = [v / 1000.0 for v in xyz_mm]
    matrix = [rotation[i] + [translation_m[i]] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]
    return {
        "translation_m": translation_m,
        "rotation_matrix": rotation,
        "quaternion_xyzw": quaternion_xyzw,
        "urdf_rpy_rad": [rx, ry, rz],
        "homogeneous_matrix": matrix,
    }


def xacro_mappings(config):
    transform = tcp_transform(config)
    fmt = lambda values: " ".join(format(value, ".17g") for value in values)
    return {
        "tcp_parent": config["frames"]["moveit_tip"],
        "tcp_child": config["frames"]["welding_tcp"],
        "tcp_xyz": fmt(transform["translation_m"]),
        "tcp_rpy": fmt(transform["urdf_rpy_rad"]),
    }
