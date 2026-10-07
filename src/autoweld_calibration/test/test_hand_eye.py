"""Synthetic tests only: no SDK, camera, controller, or robot connection."""

import math
from pathlib import Path
import shutil

import pytest

from autoweld_calibration.hand_eye import (
    add_sample, audit_pose_conventions, candidate_transforms, create_session, dobot_pose, dobot_quaternion, inverse,
    make_candidate, matrix, multiply, multiply_point, promote, verify, _write_new,
)
from autoweld_calibration.tcp import load_calibration, tcp_transform
from autoweld_calibration.ros_pose import parse_robot_return


CONFIG = Path(__file__).resolve().parents[1] / "config/calibration.yaml"


def test_synthetic_direction_and_safe_promotion(tmp_path):
    session = tmp_path / "session.yaml"
    candidate = tmp_path / "candidate.yaml"
    report = tmp_path / "report.yaml"
    config = tmp_path / "calibration.yaml"
    shutil.copy2(CONFIG, config)
    create_session(session, "BDB_5", "synthetic_001", "fixed_xyz_euler_deg", "synthetic fixture")
    raw = [0.12, -0.03, 0.24, math.cos(math.pi/6), 0.0, 0.0, math.sin(math.pi/6)]
    flange_camera = matrix(raw[:3], [raw[4], raw[5], raw[6], raw[3]])
    board_base = [0.5, 0.1, 0.7]
    for index in range(19):
        pose = [400 + index*4, 100 + index*2, 550 - index, index*2, -index, index*3]
        base_camera = multiply(dobot_pose(pose, "fixed_xyz_euler_deg"), flange_camera)
        point_camera_m = multiply_point(inverse(base_camera), board_base)
        add_sample(session, pose, "success", "calibration" if index < 15 else "validation",
                   "synthetic fixture", [1000*v for v in point_camera_m])
    make_candidate(candidate, session, raw)
    computed = verify(session, candidate)
    assert computed["hypotheses"]["flange_camera"]["rms_error_m"] < 1e-12
    assert computed["hypotheses"]["camera_flange"]["rms_error_m"] > 0.001
    _write_new(report, computed)
    with pytest.raises(ValueError, match="confirmation"):
        promote(config, session, candidate, report, "flange_camera", "wrong")
    assert load_calibration(config)["hand_eye"]["result"] is None
    with pytest.raises(ValueError, match="threshold"):
        promote(config, session, candidate, report, "camera_flange", "ACCEPT_HAND_EYE")
    backup = promote(config, session, candidate, report, "flange_camera", "ACCEPT_HAND_EYE")
    assert backup.exists()
    old = load_calibration(backup)
    new = load_calibration(config)
    assert old["hand_eye"]["result"] is None
    assert old["welding_tcp"] == new["welding_tcp"]
    assert old["payload"] == new["payload"]
    assert new["hand_eye"]["result"]["translation_m"] == pytest.approx(raw[:3])
    with pytest.raises(ValueError, match="existing"):
        promote(config, session, candidate, report, "flange_camera", "ACCEPT_HAND_EYE")


def test_stale_session_rejected(tmp_path):
    session = tmp_path / "session.yaml"
    candidate = tmp_path / "candidate.yaml"
    create_session(session, "BDB_5", "synthetic_002", "fixed_xyz_euler_deg", "synthetic fixture")
    for index in range(15):
        add_sample(session, [index, 0, 0, 0, 0, 0], "success", "calibration", "synthetic")
    make_candidate(candidate, session, [0, 0, 0, 1, 0, 0, 0])
    add_sample(session, [20, 0, 0, 0, 0, 0], "failure", "validation", "synthetic")
    with pytest.raises(ValueError, match="changed"):
        verify(session, candidate)


def test_rotation_vector_conversion_and_fail_closed(tmp_path):
    assert dobot_quaternion([0, 0, 0], "rotation_vector_deg") == [1, 0, 0, 0]
    q = dobot_quaternion([90, 0, 0], "rotation_vector_deg")
    assert q == pytest.approx([math.sqrt(0.5), math.sqrt(0.5), 0, 0])
    negative = dobot_quaternion([-270, 0, 0], "rotation_vector_deg")
    assert negative[0] >= 0
    assert sum(value*value for value in negative) == pytest.approx(1.0)
    assert dobot_pose([1000, 0, 0, 90, 0, 0], "rotation_vector_deg")[0][3] == 1.0
    with pytest.raises(ValueError, match="unverified"):
        dobot_pose([0, 0, 0, 0, 0, 0], "unverified")
    session = tmp_path / "unverified.yaml"
    create_session(session, "CGB_20", "real_unverified")
    sample = add_sample(session, [0, 0, 0, 0, 0, 0], "success", "calibration", "external log")
    assert sample["robot_T_base_Tool0_m"] is None
    assert sample["robot_quaternion_sdk_wxyz"] is None


def test_real_pose_example_and_session_metadata(tmp_path):
    raw = [-62.5055, -339.3638, 521.2677, -94.6331, 1.0131, -177.1989]
    assert parse_robot_return("0,{-62.5055,-339.3638,521.2677,-94.6331,1.0131,-177.1989},GetPose();") == raw
    # The sample's menu option 5 converts as fixed XYZ; this does NOT establish GetPose semantics.
    assert dobot_quaternion(raw[3:], "fixed_xyz_euler_deg") == pytest.approx(
        [0.023067, -0.011975, 0.735009, -0.677559], abs=1e-6)
    assert dobot_quaternion(raw[3:], "rotation_vector_deg") != pytest.approx(
        [0.023067, -0.011975, 0.735009, -0.677559], abs=1e-3)
    session = tmp_path / "session.yaml"
    create_session(session, "CGB_20", "metadata", camera_serial="WDM3525BA510C045",
                   camera_firmware="V2.5.4", user_set="calib", camera_profile="handeye")
    sample = add_sample(session, raw, "success", "calibration", "real image path",
                        feature_image_path="FeatureRecognitionResult_1.png")
    assert sample["camera_serial"] == "WDM3525BA510C045"
    assert sample["robot_quaternion_sdk_wxyz"] is None
    assert load_calibration(session)["samples"][0]["feature_image_path"] == "FeatureRecognitionResult_1.png"


def test_tool0_tool2_audit_math():
    config = load_calibration(CONFIG)
    tcp = config["welding_tcp"]
    tool2 = tcp["vendor_translation_mm"] + tcp["vendor_rx_ry_rz_deg"]
    result = audit_pose_conventions([0, 0, 0, 0, 0, 0], tool2,
                                    tcp_transform(config)["homogeneous_matrix"])
    assert result["fixed_xyz_euler_deg"]["translation_error_mm"] < 1e-9
    assert result["fixed_xyz_euler_deg"]["rotation_error_deg"] < 1e-5
    assert result["rotation_vector_deg"]["rotation_error_deg"] > 1.0
