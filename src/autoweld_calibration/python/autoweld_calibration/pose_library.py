"""Read-only references from past hand-eye sessions; never commands a robot."""

from datetime import datetime, timezone
import json
from pathlib import Path
import re
import shutil


def import_session(session_path, library_root):
    session_path = Path(session_path)
    session = json.loads(session_path.read_text(encoding="utf-8"))
    if session.get("mounting") != "eye_in_hand" or not isinstance(session.get("samples"), list):
        raise ValueError("not an AutoWeld Eye-In-Hand session")
    if not isinstance(session.get("session_id"), str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", session["session_id"]):
        raise ValueError("invalid hand-eye session id")
    library_root = Path(library_root)
    library_root.mkdir(parents=True, exist_ok=True)
    imported = []
    for sample in session["samples"]:
        if not sample.get("counted_for_solver", False):
            continue
        if not isinstance(sample.get("actual_joint_angles_deg"), list) or len(sample["actual_joint_angles_deg"]) != 6:
            raise ValueError("accepted sample lacks six actual joint angles")
        if type(sample.get("index")) is not int or sample["index"] < 1:
            raise ValueError("invalid sample index")
        pose_id = f"{session['session_id']}_sample_{sample['index']:03d}"
        entry_dir = library_root / pose_id
        if entry_dir.exists():
            if not (entry_dir / "pose.json").is_file():
                raise ValueError(f"incomplete pose library entry: {entry_dir}")
            continue
        image_source = Path(sample["sdk_recognition_image"]).resolve()
        if not image_source.is_file() or not image_source.is_relative_to(session_path.parent.resolve()):
            raise ValueError("recognition image missing or outside session")
        temporary = library_root / (pose_id + ".tmp")
        temporary.mkdir(exist_ok=False)
        shutil.copy2(image_source, temporary / "reference.png")
        record = {
            "schema_version": 1,
            "pose_id": pose_id,
            "source_session": str(session_path.parent),
            "source_sample_index": sample["index"],
            "timestamp_utc": sample["timestamp_utc"],
            "imported_utc": datetime.now(timezone.utc).isoformat(),
            "robot_raw_xyz_mm_rx_ry_rz_deg": sample["robot_raw_xyz_mm_rx_ry_rz_deg"],
            "robot_T_base_Tool0_m": sample["robot_T_base_Tool0_m"],
            "actual_joint_angles_deg": sample["actual_joint_angles_deg"],
            "camera_serial": session["camera_serial"],
            "board_model": session["board_model"],
            "reference_image": str(entry_dir / "reference.png"),
            "detection_status": "accepted_reference_only_not_a_new_sample",
            "robot_mounting_config_version": None,
        }
        with (temporary / "pose.json").open("x", encoding="utf-8") as stream:
            json.dump(record, stream, indent=2)
            stream.write("\n")
        temporary.rename(entry_dir)
        imported.append(pose_id)
    return imported


def list_references(library_root):
    root = Path(library_root)
    if not root.exists():
        return []
    entries = []
    for path in sorted(root.glob("*/pose.json")):
        entry = json.loads(path.read_text(encoding="utf-8"))
        if entry.get("schema_version") != 1 or entry.get("detection_status") != "accepted_reference_only_not_a_new_sample":
            raise ValueError(f"invalid pose reference: {path}")
        entries.append(entry)
    return entries
