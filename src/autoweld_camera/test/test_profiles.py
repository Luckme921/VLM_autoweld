from pathlib import Path
import subprocess
import sys
import yaml
import pytest

from autoweld_camera.profiles import load_profile, apply_profile, dump_profile
from autoweld_camera.capture_service import capture_command
from autoweld_camera.preview_store import prune_preview_sessions


CONFIG = Path(__file__).resolve().parents[1] / "config/mecheye_profiles.yaml"


def test_ros_service_endpoint_does_not_conflict_with_parameter_name(monkeypatch):
    from autoweld_camera.ros_backend import RosBackend
    import autoweld_camera.ros_backend as ros_backend

    class Request:
        name = ""

    class Service:
        pass
    Service.Request = Request

    class Future:
        def done(self): return True
        def exception(self): return None
        def result(self): return object()

    class Client:
        def wait_for_service(self, timeout_sec): return True
        def call_async(self, request):
            assert request.name == "Scan2DGain"
            return Future()

    class Node:
        def create_client(self, service_type, endpoint):
            assert endpoint == "/get_float_parameter"
            return Client()

    backend = RosBackend.__new__(RosBackend)
    backend.node = Node()
    backend.clients = {}
    monkeypatch.setattr(ros_backend.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    backend._call("get_float_parameter", Service, name="Scan2DGain")
    assert len(backend.clients) == 1


class FakeBackend:
    def __init__(self):
        self.camera = {"model": "Mech-Eye Welding", "serial": "WDM3525BA510C045", "ip": "192.168.5.6"}
        self.user_set = "default"
        self.parameters = {"Scan2DExposureMode": "Auto", "Scan2DExposureTime": 30.0,
                           "Scan2DGain": 0.0, "Scan2DSharpenFactor": 0.0,
                           "Scan3DGain": 2.0, "PointCloudSurfaceSmoothing": "Off",
                           "Scan3DExposureSequence": [10.0], "ProjectorPowerLevel": "Normal",
                           "ProjectorFringeCodingMode": "Accurate",
                           "ProjectorProcessingMode": "Faster"}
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


def test_optional_2d_gain_and_sharpen_are_validated_and_read_back(tmp_path):
    source = yaml.safe_load(CONFIG.read_text())
    source["profiles"]["handeye"]["scan_2d"].update(gain_db=3.0, sharpen_factor=1.5)
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(source))
    profile = load_profile(path, "handeye")
    fake = FakeBackend()
    fake.parameters.update(Scan2DGain=0.0, Scan2DSharpenFactor=0.0)
    result = apply_profile(profile, fake)
    assert result["actual"]["scan_2d.gain_db"] == 3.0
    assert result["actual"]["scan_2d.sharpen_factor"] == 1.5
    assert not fake.saved


def test_null_tbd_profiles_never_write():
    for name in ("welding_scan", "debug"):
        profile = load_profile(CONFIG, name)
        assert profile["parameters"] == {}
        fake = FakeBackend()
        result = apply_profile(profile, fake)
        assert result["actual"] == {}
        assert fake.writes == [] and not fake.saved


def test_welding_reflective_mode_is_optional_and_read_back(tmp_path):
    source = yaml.safe_load(CONFIG.read_text())
    source["profiles"]["handeye"]["projector"].update(
        fringe_coding_mode="Reflective", processing_mode="MoreComplete")
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(source))
    profile = load_profile(path, "handeye")
    fake = FakeBackend()
    result = apply_profile(profile, fake)
    assert result["actual"]["projector.fringe_coding_mode"] == "Reflective"
    assert result["actual"]["projector.processing_mode"] == "MoreComplete"
    assert not fake.saved
    assert dump_profile(fake)["projector"]["fringe_coding_mode"] == "Reflective"


def test_projector_processing_requires_reflective(tmp_path):
    source = yaml.safe_load(CONFIG.read_text())
    source["profiles"]["handeye"]["projector"].update(
        fringe_coding_mode="Accurate", processing_mode="MoreComplete")
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(source))
    with pytest.raises(ValueError, match="requires Reflective"):
        load_profile(path, "handeye")


def test_scan_exposure_array_and_projector_power(tmp_path):
    source = yaml.safe_load(CONFIG.read_text())
    handeye = source["profiles"]["handeye"]
    handeye["scan_3d"]["exposure_sequence_ms"] = [5.0, 20.0]
    handeye["projector"]["power_level"] = "Low"
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(source))
    profile = load_profile(path, "handeye")
    fake = FakeBackend()
    result = apply_profile(profile, fake)
    assert result["actual"]["scan_3d.exposure_sequence_ms"] == [5.0, 20.0]
    assert result["actual"]["projector.power_level"] == "Low"
    assert not fake.saved
    handeye["projector"]["fringe_coding_mode"] = "Reflective"
    path.write_text(yaml.safe_dump(source))
    with pytest.raises(ValueError, match="does not support multiple"):
        load_profile(path, "handeye")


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


def test_capture_outputs_and_incomplete_scan_profile():
    handeye = load_profile(CONFIG, "handeye")
    assert handeye["outputs"]["raw_ply"] and handeye["outputs"]["depth_tiff"]
    assert not handeye["outputs"]["ros_pointcloud2"]
    assert load_profile(CONFIG, "welding_scan")["user_set"] is None
    script = CONFIG.parents[1] / "scripts/camera_capture"
    result = subprocess.run([sys.executable, str(script), "--profile", "welding_scan", "--dry-run"],
                            capture_output=True, text=True)
    assert result.returncode != 0 and "no UserSet" in result.stderr


def test_capture_service_command_and_absolute_root():
    command = capture_command("/tmp/prefix", "handeye", "/tmp/pointdata")
    assert command[-4:] == ["--profile", "handeye", "--output-root", "/tmp/pointdata"]
    with pytest.raises(ValueError, match="absolute"):
        capture_command("/tmp/prefix", "handeye", "relative")
    assert capture_command("/tmp/prefix", "handeye", "/tmp/pointdata", "/tmp/roi.yaml")[-2:] == [
        "--roi", "/tmp/roi.yaml"]
    with pytest.raises(ValueError, match="absolute"):
        capture_command("/tmp/prefix", "handeye", "/tmp/pointdata", "relative_roi.yaml")


def test_capture_dry_run_unique_path_without_output(tmp_path):
    script = CONFIG.parents[1] / "scripts/camera_capture"
    runs = [subprocess.run([sys.executable, str(script), "--profile", "handeye",
                            "--output-root", str(tmp_path), "--dry-run"],
                           capture_output=True, text=True, check=True) for _ in range(2)]
    paths = [run.stdout.split("Would save to: ", 1)[1].strip() for run in runs]
    assert paths[0] != paths[1]
    assert all("/calibration/handeye_" in path for path in paths)
    assert list(tmp_path.iterdir()) == []


def test_preview_dry_run_does_not_create_data(tmp_path):
    script = CONFIG.parents[1] / "scripts/camera_capture"
    result = subprocess.run([sys.executable, str(script), "--profile", "handeye",
                             "--config", str(CONFIG), "--output-root", str(tmp_path),
                             "--preview", "--dry-run"], capture_output=True, text=True, check=True)
    assert "preview_" in result.stdout
    assert not (tmp_path / "preview").exists()


def test_preview_retention_only_removes_managed_sessions(tmp_path):
    root = tmp_path / "preview"
    root.mkdir()
    for number in range(12):
        session = root / f"preview_{number:02d}"
        session.mkdir()
        (session / "manifest.yaml").write_text(yaml.safe_dump({
            "task_id": session.name, "purpose": "sdk_preview", "managed_by": "autoweld_camera"}))
    unrelated = root / "preview_private"
    unrelated.mkdir()
    (unrelated / "manifest.yaml").write_text("purpose: other\n")
    removed = prune_preview_sessions(root)
    assert [path.name for path in removed] == ["preview_01", "preview_00"]
    assert unrelated.is_dir()
    assert len([path for path in root.iterdir() if path.name.startswith("preview_")]) == 11


def test_parser_rejects_bad_output_types(tmp_path):
    source = CONFIG.read_text()
    for changed in (source.replace("ros_pointcloud2: false", "ros_pointcloud2: true", 1),
                    source.replace("raw_ply: true", "raw_ply: null", 1),
                    source.replace("manifest: true", "manifest: false", 1)):
        path = tmp_path / "bad.yaml"
        path.write_text(changed)
        with pytest.raises(ValueError):
            load_profile(path, "handeye")
