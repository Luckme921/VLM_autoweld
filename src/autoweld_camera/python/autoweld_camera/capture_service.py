"""Pure command construction for the single-shot SDK capture service."""

from pathlib import Path


def capture_command(prefix, profile, output_root):
    root = Path(output_root).expanduser()
    if not root.is_absolute():
        raise ValueError("output_root must be absolute")
    if profile not in ("handeye", "welding_scan", "debug"):
        raise ValueError("unknown camera profile")
    return [str(Path(prefix) / "lib/autoweld_camera/camera_capture"),
            "--profile", profile, "--output-root", str(root)]
