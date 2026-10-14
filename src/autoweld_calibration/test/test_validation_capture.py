import importlib.util
from importlib.machinery import SourceFileLoader
from pathlib import Path

import yaml


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/validation_capture_once"
SPEC = importlib.util.spec_from_loader("validation_capture_once", SourceFileLoader("validation_capture_once", str(SCRIPT)))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_stationarity_thresholds():
    before = [-128.8417, -322.2606, 530.7738, -105.4807, -1.4671, -175.1504]
    after = before.copy()
    after[0] += 0.0001
    assert MODULE.stationarity(before, after)["status"] == "consistent_with_static_robot"
    after[0] += 10.0
    assert MODULE.stationarity(before, after)["status"] == "robot_pose_changed_do_not_validate"


def test_manifest_serialization(tmp_path):
    value = {"robot_pose_before": {"raw_xyz_mm_rx_ry_rz_deg": [1, 2, 3, 4, 5, 6]},
             "validation_result": {"feature_status": "pending", "base_consistency": None}}
    MODULE.save_manifest(tmp_path, value)
    assert yaml.safe_load((tmp_path / "validation.yaml").read_text()) == value
    assert not (tmp_path / "validation.yaml.tmp").exists()
