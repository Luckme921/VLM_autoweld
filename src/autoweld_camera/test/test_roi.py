"""Offline ROI contract tests; no camera or robot connection."""

import pytest
import yaml
import numpy as np
import runpy
import sys
from pathlib import Path

from autoweld_camera.roi import (adjust_bounds_mm, filter_cloud_m, fit_cloud_bounds_mm,
                                 normalize_rect, save_3d_roi, save_preview_roi,
                                 load_3d_roi, crop_ascii_xyz_ply, sample_preview_points,
                                 set_default_roi, default_roi_path)


def test_preview_sampling_is_repeatable_and_does_not_modify_raw_points():
    cloud = np.arange(3000, dtype=float).reshape(-1, 3)
    original = cloud.copy()
    shown = sample_preview_points(cloud, limit=100)
    assert shown.shape == (100, 3)
    assert np.array_equal(shown, sample_preview_points(cloud, limit=100))
    assert np.array_equal(cloud, original)
    assert not np.array_equal(shown, cloud[::10])
    assert sample_preview_points(cloud[:50], limit=100).shape == (50, 3)


def test_normalize_clamps_and_orders():
    assert normalize_rect(80, 60, -10, 120, 100, 80) == {
        "x": 0, "y": 60, "width": 80, "height": 20,
        "image_width": 100, "image_height": 80}


def test_empty_roi_rejected():
    with pytest.raises(ValueError):
        normalize_rect(10, 10, 10, 20, 100, 100)


def test_save_is_non_overwriting_and_explicitly_2d(tmp_path):
    target = tmp_path / "roi.yaml"
    rect = normalize_rect(10, 20, 50, 60, 100, 100)
    save_preview_roi(target, rect, "SERIAL", "handeye")
    data = yaml.safe_load(target.read_text())
    assert data["coordinate_system"] == "raw_2d_image_pixels"
    assert data["status"] == "preview_only_mapping_unverified"
    assert data["roi"] == rect
    with pytest.raises(FileExistsError):
        save_preview_roi(target, rect, "SERIAL", "handeye")


def test_3d_roi_m_to_mm_and_full_resolution_filter(tmp_path):
    cloud_m = np.array([[0.01, -0.02, 0.4], [0.02, -0.01, 0.5],
                        [np.nan, 0.0, 0.0], [0.1, 0.0, 0.6]])
    bounds = fit_cloud_bounds_mm(cloud_m)
    assert bounds == {"x": [10.0, 100.0], "y": [-20.0, 0.0], "z": [400.0, 600.0]}
    bounds = adjust_bounds_mm(bounds, "x", 1, -50.0)
    assert filter_cloud_m(cloud_m, bounds).shape == (2, 3)
    target = tmp_path / "roi_3d.yaml"
    save_3d_roi(target, bounds, "SERIAL", "welding_scan")
    result = yaml.safe_load(target.read_text())
    assert result["unit"] == "mm" and result["coordinate_system"] == "camera"
    assert result["bounds_mm"]["x"]["max"] == 50.0
    with pytest.raises(FileExistsError):
        save_3d_roi(target, bounds, "SERIAL", "welding_scan")


def test_3d_roi_rejects_inverted_bounds():
    bounds = {axis: [0.0, 1.0] for axis in "xyz"}
    with pytest.raises(ValueError):
        adjust_bounds_mm(bounds, "x", 0, 2.0)


def test_saved_roi_crops_full_ascii_ply_without_overwriting_raw(tmp_path):
    roi_file = tmp_path / "roi.yaml"
    bounds = {"x": [0.0, 20.0], "y": [-10.0, 10.0], "z": [400.0, 600.0]}
    save_3d_roi(roi_file, bounds, "SERIAL", "handeye")
    loaded = load_3d_roi(roi_file, "SERIAL", "handeye")
    with pytest.raises(ValueError, match="serial or profile"):
        load_3d_roi(roi_file, "OTHER", "handeye")
    source = tmp_path / "raw.ply"
    source.write_text("ply\nformat ascii 1.0\ncomment unit mm\nelement vertex 3\n"
                      "property float x\nproperty float y\nproperty float z\nend_header\n"
                      "10 0 500\n30 0 500\n15 0 450\n")
    target = tmp_path / "process" / "roi.ply"
    assert crop_ascii_xyz_ply(source, target, loaded) == 2
    assert "element vertex 2\n" in target.read_text()
    assert "30 0 500" not in target.read_text()
    assert "element vertex 3\n" in source.read_text()
    with pytest.raises(FileExistsError):
        crop_ascii_xyz_ply(source, target, loaded)


def test_preview_capture_with_saved_default_and_explicit_off(tmp_path, monkeypatch):
    from subprocess import CompletedProcess
    package = Path(__file__).resolve().parents[1]
    cli = runpy.run_path(str(package / "scripts/camera_capture"))["main"]
    serial = "WDM3525BA510C045"
    bounds = {axis: [0, 10] for axis in "xyz"}
    preset = save_3d_roi(tmp_path / "picked.yaml", bounds, serial, "handeye")
    default = set_default_roi(tmp_path, preset, serial, "handeye")
    assert default.resolve() == preset
    assert not default_roi_path(tmp_path, serial, "debug").exists()
    assert not default_roi_path(tmp_path, "OTHER", "handeye").exists()
    cloud = ("ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\n"
             "property float z\nend_header\n1 2 3\n10 20 30\n")

    def fake_sdk(cmd, **kwargs):
        raw = Path(cmd[cmd.index("--output-dir") + 1])
        raw.mkdir()
        (raw / "pointcloud.ply").write_text(cloud)
        for name in ("image_2d.png", "depth.tiff", "textured_pointcloud.ply", "camera_snapshot.yaml"):
            (raw / name).write_text("fixture")
        return CompletedProcess(cmd, 0)

    monkeypatch.setattr("subprocess.run", fake_sdk)
    args = ["camera_capture", "--config", str(package / "config/mecheye_profiles.yaml"),
            "--output-root", str(tmp_path), "--preview"]
    previous = set()
    for flags, count in [([], 1), (["--no-roi"], None), (["--roi", str(preset)], 1)]:
        monkeypatch.setattr(sys, "argv", args + flags)
        assert cli() == 0
        sessions = set((tmp_path / "preview").iterdir())
        capture, = sessions - previous
        previous = sessions
        manifest = yaml.safe_load((capture / "manifest.yaml").read_text())
        assert manifest.get("roi_point_count") == count
        assert (capture / "raw/pointcloud.ply").read_text() == cloud
        cropped = capture / "process/roi_pointcloud.ply"
        assert cropped.exists() == bool(count)
        if count:
            assert cropped.read_text().endswith("end_header\n1 2 3\n")
            assert manifest["files"][cropped.name]["path"] == str(cropped)
