"""Retention confined to AutoWeld-managed SDK preview captures."""

from pathlib import Path
import shutil

import yaml


def prune_preview_sessions(preview_root, keep=10):
    """Keep the newest managed preview sessions; never touch tasks/calibration."""
    root = Path(preview_root)
    if root.name != "preview" or root.is_symlink() or not root.is_dir() or keep < 1:
        raise ValueError("invalid managed preview root or retention limit")
    sessions = []
    for path in root.iterdir():
        if not path.is_dir() or path.is_symlink() or not path.name.startswith("preview_"):
            continue
        manifest = path / "manifest.yaml"
        if not manifest.is_file() or manifest.is_symlink():
            continue
        try:
            data = yaml.safe_load(manifest.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            continue
        if (not isinstance(data, dict) or data.get("task_id") != path.name or
            data.get("purpose") != "sdk_preview" or
            data.get("managed_by") != "autoweld_camera"):
            continue
        sessions.append(path)
    sessions.sort(key=lambda path: path.name, reverse=True)
    removed = []
    for path in sessions[keep:]:
        shutil.rmtree(path)
        removed.append(path)
    return removed
