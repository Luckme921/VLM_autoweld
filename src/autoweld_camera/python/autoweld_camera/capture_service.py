"""Pure command construction for the single-shot SDK capture service."""

from pathlib import Path


def capture_command(prefix, profile, output_root, roi_file=None):
    root = Path(output_root).expanduser()
    if not root.is_absolute():
        raise ValueError("output_root must be absolute")
    if profile not in ("handeye", "welding_scan", "debug"):
        raise ValueError("unknown camera profile")
    command = [str(Path(prefix) / "lib/autoweld_camera/camera_capture"),
               "--profile", profile, "--output-root", str(root)]
    if roi_file:
        roi = Path(roi_file).expanduser()
        if not roi.is_absolute():
            raise ValueError("roi_file must be an absolute path")
        command.extend(("--roi", str(roi)))
    return command
