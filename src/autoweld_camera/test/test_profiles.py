from pathlib import Path
import subprocess
import sys
import yaml
import pytest

from autoweld_camera.profiles import load_profile, apply_profile, dump_profile


CONFIG = Path(__file__).resolve().parents[1] / "config/mecheye_profiles.yaml"


class FakeBackend:
    def __init__(self):
        self.camera = {"model": "Mech-Eye Welding", "serial": "WDM3525BA510C045", "ip": "192.168.5.6"}
        self.user_set = "default"
        self.parameters = {"Scan2DExposureMode": "Auto", "Scan2DExposureTime": 30.0,
                           "Scan3DGain": 2.0, "PointCloudSurfaceSmoothing": "Off"}
        self.writes = []
        self.saved = False

    def identity(self): return self.camera
    def get_user_set(self): return self.user_set
    def set_user_set(self, value): self.user_set = value; self.writes.append(("UserSet", value))
    def get_parameter(self, name, kind): return self.parameters[name]
    def set_parameter(self, name, kind, value):
        self.parameters[name] = value
        self.writes.append((name, value))
    def save_to_device(self): self.saved = True


def test_handeye_runtime_readback_and_serialization():
    profile = load_profile(CONFIG, "handeye")
    assert profile["status"]["exposure_time_status"] == "provisional"
    assert len(profile["parameters"]) == 2
    fake = FakeBackend()
    result = apply_profile(profile, fake)
    assert result["expected"] == result["actual"]
    assert fake.writes == [("UserSet", "calib"), ("Scan2DExposureMode", "Timed"),
                           ("Scan2DExposureTime", 900.0)]
    assert not fake.saved
    snapshot = dump_profile(fake)
    assert yaml.safe_load(yaml.safe_dump(snapshot))["scan_2d"]["exposure_time_ms"] == 900.0
    assert snapshot["scan_3d"]["gain_db"] == 2.0
    assert snapshot["point_cloud"]["surface_smoothing"] == "Off"


def test_null_tbd_profiles_never_write():
    for name in ("welding_scan", "debug"):
        profile = load_profile(CONFIG, name)
        assert profile["parameters"] == {}
        fake = FakeBackend()
        result = apply_profile(profile, fake)
        assert result["actual"] == {}
        assert fake.writes == [] and not fake.saved


def test_wrong_camera_and_failed_readback_never_persist():
    profile = load_profile(CONFIG, "handeye")
    fake = FakeBackend()
    fake.camera["serial"] = "other"
    with pytest.raises(ValueError, match="serial mismatch"):
        apply_profile(profile, fake)
    assert fake.writes == []
    fake = FakeBackend()
    fake.set_parameter = lambda *args: None
    with pytest.raises(ValueError, match="readback mismatch"):
        apply_profile(profile, fake, save_to_device=True)
    assert not fake.saved


def test_explicit_persistence_only():
    fake = FakeBackend()
    result = apply_profile(load_profile(CONFIG, "handeye"), fake, save_to_device=True)
    assert result["saved_to_device"] and fake.saved
    with pytest.raises(ValueError, match="without an explicit UserSet"):
        apply_profile(load_profile(CONFIG, "debug"), FakeBackend(), save_to_device=True)


def test_parser_rejects_duplicate_unknown_and_bad_values(tmp_path):
    source = CONFIG.read_text()
    for change, match in [
        (source + "\nprofiles: {}\n", "duplicate profile key"),
        (source.replace("900.0", "1000.0"), "invalid scan_2d.exposure_time_ms"),
        (source.replace("surface_smoothing: null", "surface_smoothing: Wrong", 1),
         "invalid point_cloud.surface_smoothing"),
        (source.replace("gain_db: null", "gain_db: 5.0", 1).replace("device_user_set: calib", "device_user_set: null", 1),
         "explicit UserSet"),
    ]:
        path = tmp_path / "profile.yaml"
        path.write_text(change)
        with pytest.raises(ValueError, match=match):
            load_profile(path, "handeye")


def test_unavailable_dump_fields_are_null():
    fake = FakeBackend()
    original = fake.get_parameter
    fake.get_parameter = lambda name, kind: (_ for _ in ()).throw(RuntimeError("unsupported")) if name == "Scan3DGain" else original(name, kind)
    snapshot = dump_profile(fake)
    assert snapshot["scan_3d"]["gain_db"] is None
    assert "scan_3d.gain_db" in snapshot["unavailable"]


def test_cli_default_is_offline_dry_run():
    script = CONFIG.parents[1] / "scripts/camera_profile_apply"
    result = subprocess.run([sys.executable, str(script), "--config", str(CONFIG),
                             "--profile", "handeye"], capture_output=True, text=True, check=True)
    assert "DRY RUN: no ROS2 service called" in result.stdout
    assert "900.0" in result.stdout
