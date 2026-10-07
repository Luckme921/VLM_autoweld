"""Purely offline checks of the verified Tool0 -> Tool2 conversion."""

import copy
import math
from pathlib import Path

import pytest

from autoweld_calibration.tcp import load_calibration, tcp_transform, xacro_mappings


CONFIG = Path(__file__).resolve().parents[1] / "config/calibration.yaml"


def test_verified_conversion():
    config = load_calibration(CONFIG)
    result = tcp_transform(config)
    assert result["translation_m"] == pytest.approx(
        [value / 1000 for value in config["welding_tcp"]["vendor_translation_mm"]]
    )
    assert result["urdf_rpy_rad"] == pytest.approx(
        [math.radians(value) for value in config["welding_tcp"]["vendor_rx_ry_rz_deg"]]
    )
    rotation = result["rotation_matrix"]
    for i in range(3):
        for j in range(3):
            dot = sum(rotation[k][i] * rotation[k][j] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)
    x, y, z, w = result["quaternion_xyzw"]
    assert x*x + y*y + z*z + w*w == pytest.approx(1.0, abs=1e-12)
    assert rotation[0][0] == pytest.approx(1 - 2*(y*y + z*z), abs=1e-12)
    assert rotation[1][2] == pytest.approx(2*(y*z - w*x), abs=1e-12)
    assert rotation[2][1] == pytest.approx(2*(y*z + w*x), abs=1e-12)
    assert result["homogeneous_matrix"][3] == [0.0, 0.0, 0.0, 1.0]
    assert xacro_mappings(config)["tcp_parent"] == "Link6"


def test_unverified_convention_fails_closed():
    config = load_calibration(CONFIG)
    bad = copy.deepcopy(config)
    bad["welding_tcp"]["vendor_orientation_convention"] = "rotation_vector_deg"
    with pytest.raises(ValueError):
        tcp_transform(bad)
    bad = copy.deepcopy(config)
    bad["frames"]["model_flange_alignment"] = "exact"
    with pytest.raises(ValueError):
        tcp_transform(bad)
