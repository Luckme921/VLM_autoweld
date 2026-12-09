"""Offline hand-eye records and validation. No device or ROS connections."""

import hashlib
import math
import os
from pathlib import Path
import re
import shutil
import stat
import tempfile
from datetime import datetime, timezone

import yaml

from .tcp import load_calibration


BOARD_MODELS = {"BDB_5", "BDB_6", "BDB_7", "OCB_5", "OCB_10", "OCB_15", "OCB_20", "CGB_20", "CGB_35", "CGB_50"}


def numbers(value, count, name):
    if not isinstance(value, (list, tuple)) or len(value) != count or any(
        type(item) not in (int, float) or not math.isfinite(item) for item in value
    ):
        raise ValueError(f"{name} must have {count} finite numbers")
    return [float(item) for item in value]


def quaternion_matrix(quaternion):
    x, y, z, w = numbers(quaternion, 4, "quaternion_xyzw")
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if abs(norm - 1.0) > 0.01:
        raise ValueError("quaternion is not unit length")
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ]


def dobot_quaternion(raw_angles_deg, convention):
    """Convert an explicitly selected convention; result order is SDK qW,qX,qY,qZ."""
    rx, ry, rz = numbers(raw_angles_deg, 3, "DOBOT angles")
    if convention == "rotation_vector_deg":
        length = math.sqrt(rx*rx + ry*ry + rz*rz)
        if length < 1e-12:
            return [1.0, 0.0, 0.0, 0.0]
        scale = math.sin(math.radians(length)/2) / length
        q = [math.cos(math.radians(length)/2), rx*scale, ry*scale, rz*scale]
    elif convention == "fixed_xyz_euler_deg":
        x, y, z = (math.radians(v)/2 for v in (rx, ry, rz))
        cx, sx, cy, sy, cz, sz = math.cos(x), math.sin(x), math.cos(y), math.sin(y), math.cos(z), math.sin(z)
        q = [cx*cy*cz + sx*sy*sz, sx*cy*cz - cx*sy*sz,
             cx*sy*cz + sx*cy*sz, cx*cy*sz - sx*sy*cz]
    else:
        raise ValueError("DOBOT pose convention is unverified")
    norm = math.sqrt(sum(v*v for v in q))
    q = [v/norm for v in q]
    return [-v for v in q] if q[0] < 0 else q


def matrix(translation_m, quaternion_xyzw):
    translation = numbers(translation_m, 3, "translation_m")
    rotation = quaternion_matrix(quaternion_xyzw)
    return [rotation[i] + [translation[i]] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def inverse(transform):
    return [
        [transform[j][i] for j in range(3)] + [-sum(transform[j][i]*transform[j][3] for j in range(3))]
        for i in range(3)
    ] + [[0.0, 0.0, 0.0, 1.0]]


def multiply_point(transform, point):
    point = numbers(point, 3, "point")
    return [sum(transform[i][j]*point[j] for j in range(3)) + transform[i][3] for i in range(3)]


def multiply(first, second):
    return [[sum(first[i][k]*second[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def audit_pose_conventions(tool0_raw, tool2_raw, known_tool0_tool2):
    """Compare two GetPose hypotheses against an independently measured fixed Tool2 transform."""
    result = {}
    for convention in ("fixed_xyz_euler_deg", "rotation_vector_deg"):
        relative = multiply(inverse(dobot_pose(tool0_raw, convention)), dobot_pose(tool2_raw, convention))
        translation_error_mm = 1000 * math.dist([relative[i][3] for i in range(3)],
                                                [known_tool0_tool2[i][3] for i in range(3)])
        rotation_trace = sum(relative[k][i] * known_tool0_tool2[k][i]
                             for i in range(3) for k in range(3))
        angle_error_deg = math.degrees(math.acos(max(-1.0, min(1.0, (rotation_trace - 1) / 2))))
        result[convention] = {"translation_error_mm": translation_error_mm,
                              "rotation_error_deg": angle_error_deg}
    return result


def dobot_pose(raw, convention):
    """GetPose(user=0,tool=0): mm plus explicitly audited orientation."""
    x, y, z, rx, ry, rz = numbers(raw, 6, "GetPose Tool0")
    qw, qx, qy, qz = dobot_quaternion([rx, ry, rz], convention)
    rotation = quaternion_matrix([qx, qy, qz, qw])
    return [rotation[i] + [[x, y, z][i] / 1000.0] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _write_new(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, sort_keys=False, allow_unicode=True)
        stream.flush()
        os.fsync(stream.fileno())


def _load(path):
    value = load_calibration(path)
    return value


def create_session(path, board_model, session_id, convention="unverified", convention_evidence=None,
                   camera_serial=None, camera_firmware=None, user_set=None, camera_profile=None):
    if board_model not in BOARD_MODELS:
        raise ValueError("unknown SDK calibration board model")
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", session_id):
        raise ValueError("invalid session_id")
    if convention not in ("unverified", "fixed_xyz_euler_deg", "rotation_vector_deg"):
        raise ValueError("unknown robot pose convention")
    if convention != "unverified" and not convention_evidence:
        raise ValueError("verified convention requires evidence")
    _write_new(path, {
        "schema_version": 1,
        "session_id": session_id,
        "mounting": "eye_in_hand",
        "board_model": board_model,
        "sdk_version": "2.6.0",
        "robot_pose_convention": convention,
        "robot_pose_convention_evidence": convention_evidence,
        "camera_serial": camera_serial,
        "camera_firmware": camera_firmware,
        "device_user_set": user_set,
        "camera_profile": camera_profile,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "samples": [],
    })


def add_sample(path, raw_pose, detection, phase, evidence, point_camera_mm=None, feature_image_path=None):
    """Record externally observed SDK evidence; never claims to call the SDK itself."""
    session = _load(path)
    if session.get("mounting") != "eye_in_hand" or session.get("sdk_version") != "2.6.0":
        raise ValueError("unexpected session type/version")
    if detection not in ("success", "failure") or phase not in ("calibration", "validation"):
        raise ValueError("invalid detection or phase")
    if not isinstance(evidence, str) or not evidence.strip():
        raise ValueError("external detection evidence is required")
    raw_pose = numbers(raw_pose, 6, "GetPose Tool0")
    if detection == "success" and point_camera_mm is None and phase == "validation":
        raise ValueError("validation requires a measured camera point")
    if detection == "failure" and point_camera_mm is not None:
        raise ValueError("failed detection cannot provide a measured point")
    if point_camera_mm is not None:
        point_camera_mm = numbers(point_camera_mm, 3, "point_camera_mm")
    samples = session.get("samples")
    if not isinstance(samples, list):
        raise ValueError("invalid samples")
    convention = session.get("robot_pose_convention", "unverified")
    converted = None if convention == "unverified" else dobot_pose(raw_pose, convention)
    sdk_quaternion = None if convention == "unverified" else dobot_quaternion(raw_pose[3:], convention)
    sample = {
        "index": len(samples) + 1,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "phase": phase,
        "robot_pose_source": "GetPose(user=0,tool=0)",
        "robot_raw_xyz_mm_rx_ry_rz_deg": raw_pose,
        "robot_pose_convention": convention,
        "robot_quaternion_sdk_wxyz": sdk_quaternion,
        "robot_T_base_Tool0_m": converted,
        "sdk_detection": detection,
        "detection_evidence": evidence.strip(),
        "feature_image_path": feature_image_path,
        "camera_serial": session.get("camera_serial"),
        "device_user_set": session.get("device_user_set"),
        "camera_profile": session.get("camera_profile"),
        "board_model": session.get("board_model"),
        "point_camera_mm": point_camera_mm,
    }
    samples.append(sample)
    # Add one sample, then replace the session file atomically.
    _replace_file(path, yaml.safe_dump(session, sort_keys=False, allow_unicode=True))
    return sample


def _replace_file(path, content):
    path = Path(path)
    original_mode = stat.S_IMODE(path.stat().st_mode)
    fd, temp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        os.fchmod(fd, original_mode)
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, path)
    finally:
        if os.path.exists(temp_name):
            os.unlink(temp_name)


def make_candidate(path, session_path, sdk_values):
    """Preserve SDK's raw x,y,z,qW,qX,qY,qZ without claiming a direction."""
    values = numbers(sdk_values, 7, "SDK result")
    quaternion = [values[4], values[5], values[6], values[3]]
    quaternion_matrix(quaternion)
    session = _load(session_path)
    successes = sum(sample.get("phase") == "calibration" and sample.get("sdk_detection") == "success"
                    for sample in session.get("samples", []))
    if successes < 15:
        raise ValueError("SDK requires at least 15 successful calibration poses")
    distinct_poses = {tuple(sample["robot_raw_xyz_mm_rx_ry_rz_deg"])
                      for sample in session["samples"]
                      if sample.get("phase") == "calibration" and sample.get("sdk_detection") == "success"}
    if len(distinct_poses) < 15:
        raise ValueError("SDK requires 15 distinct successful calibration poses")
    candidate = {
        "schema_version": 1,
        "status": "convention_unverified" if session.get("robot_pose_convention") == "unverified" else "direction_unverified",
        "session_id": session["session_id"],
        "session_sha256": _sha256(session_path),
        "sdk_version": "2.6.0",
        "robot_pose_convention": session.get("robot_pose_convention", "unverified"),
        "sdk_result_raw_xyz_m_qw_qx_qy_qz": values,
        "sdk_output_direction": "TBD",
        "created_utc": datetime.now(timezone.utc).isoformat(),
    }
    _write_new(path, candidate)
    return candidate


def candidate_transforms(candidate):
    values = numbers(candidate["sdk_result_raw_xyz_m_qw_qx_qy_qz"], 7, "SDK result")
    direct = matrix(values[:3], [values[4], values[5], values[6], values[3]])
    return {"flange_camera": direct, "camera_flange": inverse(direct)}


def verify(session_path, candidate_path):
    session, candidate = _load(session_path), _load(candidate_path)
    if candidate.get("status") != "direction_unverified" or candidate.get("session_id") != session.get("session_id"):
        raise ValueError("candidate/session mismatch")
    convention = session.get("robot_pose_convention", "unverified")
    if convention not in ("fixed_xyz_euler_deg", "rotation_vector_deg") or candidate.get("robot_pose_convention") != convention:
        raise ValueError("robot pose convention is unverified or changed")
    if candidate.get("session_sha256") != _sha256(session_path):
        raise ValueError("session changed after candidate creation")
    samples = [sample for sample in session.get("samples", []) if sample.get("phase") == "validation"
               and sample.get("sdk_detection") == "success" and sample.get("point_camera_mm") is not None]
    if len(samples) < 3:
        raise ValueError("need at least three held-out validation observations")
    poses = [dobot_pose(sample["robot_raw_xyz_mm_rx_ry_rz_deg"], convention) for sample in samples]
    if max(math.dist([pose[i][3] for i in range(3)], [poses[0][i][3] for i in range(3)])
           for pose in poses) < 0.01:
        raise ValueError("validation robot poses need at least 10 mm translation diversity")
    result = {}
    for direction, flange_camera in candidate_transforms(candidate).items():
        points = []
        for sample in samples:
            pose = dobot_pose(sample["robot_raw_xyz_mm_rx_ry_rz_deg"], convention)
            point = [v / 1000.0 for v in numbers(sample["point_camera_mm"], 3, "point_camera_mm")]
            points.append(multiply_point(multiply(pose, flange_camera), point))
        mean = [sum(point[i] for point in points) / len(points) for i in range(3)]
        errors = [math.dist(point, mean) for point in points]
        result[direction] = {
            "transformed_points_base_m": points,
            "mean_position_base_m": mean,
            "max_error_m": max(errors),
            "rms_error_m": math.sqrt(sum(error*error for error in errors) / len(errors)),
        }
    return {
        "schema_version": 1,
        "session_id": session["session_id"],
        "session_sha256": _sha256(session_path),
        "candidate_sha256": _sha256(candidate_path),
        "validation_sample_indices": [sample["index"] for sample in samples],
        "hypotheses": result,
        "meaning": "raw SDK result as T_flange_camera or T_camera_flange; validation points must be one fixed physical point",
    }


def promote(config_path, session_path, candidate_path, report_path, direction, confirmation,
            max_rms_m=0.005, replace_existing=False):
    """Only mutate hand_eye after held-out validation and explicit operator acceptance."""
    expected_confirmation = "ACCEPT_REPLACE_HAND_EYE" if replace_existing else "ACCEPT_HAND_EYE"
    if confirmation != expected_confirmation or direction not in ("flange_camera", "camera_flange"):
        raise ValueError("explicit confirmation and direction are required")
    if not math.isfinite(max_rms_m) or max_rms_m <= 0:
        raise ValueError("max_rms_m must be finite and positive")
    report = _load(report_path)
    fresh = verify(session_path, candidate_path)
    if report != fresh:
        raise ValueError("validation report is stale or modified")
    chosen = report["hypotheses"][direction]
    other = report["hypotheses"]["camera_flange" if direction == "flange_camera" else "flange_camera"]
    if (chosen["rms_error_m"] > max_rms_m or chosen["max_error_m"] > 2*max_rms_m
            or chosen["rms_error_m"] * 2 >= other["rms_error_m"]):
        raise ValueError("chosen direction does not pass error/separation thresholds")
    config = load_calibration(config_path)
    if config["hand_eye"].get("mounting") != "eye_in_hand":
        raise ValueError("unexpected hand_eye mounting")
    if config["hand_eye"].get("result") is not None and not replace_existing:
        raise ValueError("existing hand_eye result requires --replace-existing and stronger confirmation")
    transform = candidate_transforms(_load(candidate_path))[direction]
    # Rotation matrix -> quaternion: invert raw quaternion when the inverse hypothesis wins.
    raw = _load(candidate_path)["sdk_result_raw_xyz_m_qw_qx_qy_qz"]
    q = [raw[4], raw[5], raw[6], raw[3]]
    if direction == "camera_flange":
        q = [-q[0], -q[1], -q[2], q[3]]
    qnorm = math.sqrt(sum(value*value for value in q))
    q = [value/qnorm for value in q]
    hand_eye = dict(config["hand_eye"])
    hand_eye.update({
        "status": "measured_validated",
        "robot_pose_convention_status": "verified_for_session",
        "robot_pose_convention": _load(session_path)["robot_pose_convention"],
        "robot_pose_convention_evidence": _load(session_path)["robot_pose_convention_evidence"],
        "sdk_output_direction": "T_flange_camera" if direction == "flange_camera" else "T_camera_flange",
        "calibration_date": datetime.now(timezone.utc).date().isoformat(),
        "result": {
            "transform": "T_flange_camera",
            "translation_m": [transform[i][3] for i in range(3)],
            "quaternion_xyzw": q,
            "homogeneous_matrix": transform,
            "session_id": report["session_id"],
            "camera_serial": _load(session_path).get("camera_serial"),
            "valid_validation_sample_count": len(report["validation_sample_indices"]),
            "validation_rms_error_m": chosen["rms_error_m"],
            "validation_max_error_m": chosen["max_error_m"],
            "sdk_version": "2.6.0",
        },
    })
    original = Path(config_path).read_text(encoding="utf-8")
    replacement = yaml.safe_dump({"hand_eye": hand_eye}, sort_keys=False, allow_unicode=True)
    updated, count = re.subn(r"(?ms)^hand_eye:\n.*?(?=^payload:)", replacement + "\n", original)
    if count != 1:
        raise ValueError("cannot isolate hand_eye section; refusing rewrite")
    config_path = Path(config_path)
    backup = config_path.with_name(config_path.name + ".backup-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    if backup.exists():
        raise FileExistsError(backup)
    shutil.copy2(config_path, backup)
    _replace_file(config_path, updated)
    return backup
