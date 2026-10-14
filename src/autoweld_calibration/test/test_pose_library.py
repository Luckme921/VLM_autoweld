"""Offline guided-session storage tests; never connect to ROS or hardware."""

import json

from autoweld_calibration.pose_library import import_session, list_references


def test_import_is_reference_only_and_idempotent(tmp_path):
    session_dir = tmp_path / "handeye_mock"
    image = session_dir / "samples/sample_001/sdk_recognition.png"
    image.parent.mkdir(parents=True)
    image.write_bytes(b"mock image")
    samples = []
    for index, accepted in ((1, True), (2, False)):
        samples.append({
            "index": index, "timestamp_utc": "2026-10-13T00:00:00Z",
            "counted_for_solver": accepted, "actual_joint_angles_deg": [1, 2, 3, 4, 5, 6],
            "robot_raw_xyz_mm_rx_ry_rz_deg": [10, 20, 30, 0, 0, 0],
            "robot_T_base_Tool0_m": [[1, 0, 0, .01], [0, 1, 0, .02],
                                     [0, 0, 1, .03], [0, 0, 0, 1]],
            "sdk_recognition_image": str(image),
        })
    session = {"mounting": "eye_in_hand", "session_id": "handeye_mock",
               "camera_serial": "mock", "board_model": "CGB_20", "samples": samples}
    session_path = session_dir / "session.json"
    session_path.write_text(json.dumps(session), encoding="utf-8")
    library = tmp_path / "pose_library"
    assert import_session(session_path, library) == ["handeye_mock_sample_001"]
    assert import_session(session_path, library) == []
    references = list_references(library)
    assert len(references) == 1
    assert references[0]["actual_joint_angles_deg"] == [1, 2, 3, 4, 5, 6]
    assert references[0]["detection_status"] == "accepted_reference_only_not_a_new_sample"
    assert (library / "handeye_mock_sample_001/reference.png").read_bytes() == b"mock image"
