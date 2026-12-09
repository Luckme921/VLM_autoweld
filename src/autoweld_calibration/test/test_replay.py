"""Replay gates are offline and never call a robot."""

import json

import pytest

from autoweld_calibration.replay import load_reference


def test_reference_requires_sdk_accepted_sample(tmp_path):
    session = tmp_path / "handeye_old"
    session.mkdir()
    image = session / "raw.png"
    image.write_bytes(b"fixture")
    (session / "session.json").write_text(json.dumps({"session_id": "handeye_old", "camera_serial": "mock", "board_model": "CGB_20", "samples": [{
        "index": 1, "counted_for_solver": True, "sdk_error_code": 0,
        "status": "accepted", "sdk_recognition_image": str(image)}]}))
    library = tmp_path / "library"
    entry = library / "pose_001"
    entry.mkdir(parents=True)
    record = {"pose_id": "pose_001", "detection_status": "accepted_reference_only_not_a_new_sample",
              "board_model": "CGB_20", "camera_serial": "mock", "actual_joint_angles_deg": [1, 2, 3, 4, 5, 6],
              "source_session": str(session), "source_sample_index": 1}
    (entry / "pose.json").write_text(json.dumps(record))
    assert load_reference(library, "pose_001", "mock")["actual_joint_angles_deg"] == [1, 2, 3, 4, 5, 6]
    with pytest.raises(ValueError, match="different calibration session"):
        load_reference(library, "pose_001", reference_session="handeye_other")
    with pytest.raises(ValueError, match="invalid pose ID"):
        load_reference(library, "../escape")
