"""Small, offline-testable Mech-Eye runtime profile contract."""

import math
from pathlib import Path
import yaml


class _UniqueLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if key in result:
            raise ValueError(f"duplicate profile key: {key}")
        result[key] = loader.construct_object(value_node)
    return result


_UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)

# SDK 2.6.0 parameter headers. Presence in a header does not prove camera support.
PARAMETERS = {
    "scan_2d": {
        "exposure_mode": ("Scan2DExposureMode", "enum", {"Timed", "Auto", "HDR", "Flash"}),
        "exposure_time_ms": ("Scan2DExposureTime", "float", (0.1, 999.0)),
    },
    "scan_3d": {"gain_db": ("Scan3DGain", "float", (0.0, 16.0))},
    "point_cloud": {"surface_smoothing": (
        "PointCloudSurfaceSmoothing", "enum", {"Off", "Weak", "Normal", "Strong"})},
}


def _unset(value):
    return value is None or value == "TBD"


def load_profile(path, name):
    with Path(path).open(encoding="utf-8") as stream:
        config = yaml.load(stream, Loader=_UniqueLoader)
    if not isinstance(config, dict) or config.get("schema_version") != 1:
        raise ValueError("unsupported camera profile schema")
    camera, profiles = config.get("camera"), config.get("profiles")
    if not isinstance(camera, dict) or not isinstance(profiles, dict) or name not in profiles:
        raise ValueError("camera or profile missing")
    if not all(isinstance(camera.get(k), str) and camera[k] for k in ("model", "serial", "ip")):
        raise ValueError("camera identity incomplete")
    source = profiles[name]
    if not isinstance(source, dict) or set(source) - {"device_user_set", "scan_2d", "scan_3d", "point_cloud", "status"}:
        raise ValueError("invalid profile keys")
    user_set = source.get("device_user_set")
    if not _unset(user_set) and (not isinstance(user_set, str) or not user_set.strip()):
        raise ValueError("invalid UserSet")
    values = {}
    for section, fields in PARAMETERS.items():
        raw = source.get(section)
        if _unset(raw):
            raw = {}
        if not isinstance(raw, dict) or set(raw) - set(fields):
            raise ValueError(f"invalid {section} keys")
        for key, (_, kind, allowed) in fields.items():
            value = raw.get(key)
            if _unset(value):
                continue
            if kind == "enum":
                if value not in allowed:
                    raise ValueError(f"invalid {section}.{key}: {value}")
            elif type(value) not in (int, float) or not math.isfinite(value) or not allowed[0] <= value <= allowed[1]:
                raise ValueError(f"invalid {section}.{key}: {value}")
            values[f"{section}.{key}"] = float(value) if kind == "float" else value
    if values and _unset(user_set):
        raise ValueError("configured parameters require an explicit UserSet")
    return {"camera": camera, "name": name, "user_set": None if _unset(user_set) else user_set,
            "parameters": values, "status": source.get("status")}


def _read(backend, key):
    section, field = key.split(".")
    sdk_name, kind, _ = PARAMETERS[section][field]
    return backend.get_parameter(sdk_name, kind)


def _matches(expected, actual):
    return (type(actual) in (int, float) and math.isclose(expected, actual, abs_tol=0.01)
            if type(expected) is float else expected == actual)


def apply_profile(profile, backend, save_to_device=False):
    """Identity-gated writes, immediate readback; persistence only when explicit."""
    actual = backend.identity()
    for key in ("model", "serial", "ip"):
        if actual.get(key) != profile["camera"][key]:
            raise ValueError(f"camera {key} mismatch: expected {profile['camera'][key]}, got {actual.get(key)}")
    previous_set = backend.get_user_set()
    target_set = profile["user_set"]
    if target_set is not None and previous_set != target_set:
        backend.set_user_set(target_set)
    if target_set is not None and backend.get_user_set() != target_set:
        raise ValueError("UserSet readback mismatch; device was NOT saved")
    before, after = {}, {}
    # Mode first, then exposure: some devices only expose timed exposure in Timed mode.
    for key, expected in profile["parameters"].items():
        sdk_name, kind, _ = PARAMETERS[key.split(".")[0]][key.split(".")[1]]
        before[key] = _read(backend, key)
        if not _matches(expected, before[key]):
            backend.set_parameter(sdk_name, kind, expected)
        after[key] = _read(backend, key)
        if not _matches(expected, after[key]):
            raise ValueError(f"{key} readback mismatch: expected={expected}, actual={after[key]}; device was NOT saved")
    if save_to_device:
        if target_set is None:
            raise ValueError("cannot persist a profile without an explicit UserSet")
        backend.save_to_device()
    return {"identity": actual, "previous_user_set": previous_set,
            "selected_user_set": backend.get_user_set(), "before": before,
            "expected": profile["parameters"], "actual": after,
            "saved_to_device": bool(save_to_device), "status": profile["status"]}


def dump_profile(backend):
    """Snapshot only project parameters; unsupported reads stay null."""
    result = {"camera": backend.identity(), "device_user_set": backend.get_user_set()}
    unavailable = {}
    for section, fields in PARAMETERS.items():
        result[section] = {}
        for field in fields:
            key = f"{section}.{field}"
            try:
                result[section][field] = _read(backend, key)
            except (RuntimeError, TimeoutError, ValueError) as error:
                result[section][field] = None
                unavailable[key] = str(error)
    result["unavailable"] = unavailable
    return result
