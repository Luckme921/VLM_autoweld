"""Validate historical hand-eye poses before offering a MoveIt replay."""

import json
import math
from pathlib import Path
import re


def load_reference(library, pose_id, expected_serial=None, reference_session=None):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,120}", pose_id):
        raise ValueError("invalid pose ID")
    root = Path(library).expanduser().resolve()
    entry = root / pose_id
    if entry.is_symlink() or not entry.is_dir() or entry.resolve().parent != root:
        raise ValueError("pose reference not found or unsafe")
    record_path = entry / "pose.json"
    if record_path.is_symlink():
        raise ValueError("symlinked pose record rejected")
    record = json.loads(record_path.read_text(encoding="utf-8"))
    if record.get("pose_id") != pose_id or record.get("detection_status") != "accepted_reference_only_not_a_new_sample":
        raise ValueError("invalid historical pose record")
    if record.get("board_model") != "CGB_20":
        raise ValueError("board model mismatch")
    if expected_serial and record.get("camera_serial") != expected_serial:
        raise ValueError("camera serial mismatch")
    joints = record.get("actual_joint_angles_deg")
    if not isinstance(joints, list) or len(joints) != 6 or any(type(v) not in (int, float) or not math.isfinite(v) for v in joints):
        raise ValueError("six finite recorded joint angles required")
    source = Path(record["source_session"]).resolve()
    session = json.loads((source / "session.json").read_text(encoding="utf-8"))
    if session.get("session_id") != source.name or (reference_session and session.get("session_id") != reference_session):
        raise ValueError("historical pose belongs to a different calibration session")
    if session.get("camera_serial") != record.get("camera_serial") or session.get("board_model") != record.get("board_model"):
        raise ValueError("reference/session identity mismatch")
    matches = [s for s in session["samples"] if s.get("index") == record["source_sample_index"]]
    if len(matches) != 1 or not matches[0].get("counted_for_solver"):
        raise ValueError("source sample is not accepted")
    sample = matches[0]
    if sample.get("sdk_error_code") != 0 or sample.get("status") != "accepted":
        raise ValueError("source sample was not accepted by Mech-Eye SDK")
    image = Path(sample["sdk_recognition_image"]).resolve()
    if not image.is_file() or not image.is_relative_to(source):
        raise ValueError("SDK recognition image missing or outside session")
    return record
