"""Preview ROI contract. A 2D pixel rectangle is not a 3D point-cloud crop."""

from pathlib import Path
import os
import math
import uuid
import yaml


def default_roi_path(root, camera_serial, profile):
    for part in (camera_serial, profile):
        if not part or Path(part).name != part or part in (".", ".."):
            raise ValueError("invalid camera serial or profile")
    return Path(root) / "roi_presets" / "defaults" / camera_serial / (profile + ".yaml")


def set_default_roi(root, preset, camera_serial, profile):
    """Atomically select an immutable saved preset, scoped to the camera/profile."""
    preset = Path(preset).resolve(strict=True)
    load_3d_roi(preset, camera_serial, profile)
    target = default_roi_path(root, camera_serial, profile)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(uuid.uuid4().hex + ".tmp")
    temporary.symlink_to(preset)
    try:
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


class EmptyROI(ValueError):
    pass


def normalize_rect(x1, y1, x2, y2, width, height):
    if width <= 0 or height <= 0:
        raise ValueError("image dimensions must be positive")
    x0, x1 = sorted((max(0, min(width, int(x1))), max(0, min(width, int(x2)))))
    y0, y1 = sorted((max(0, min(height, int(y1))), max(0, min(height, int(y2)))))
    if x1 <= x0 or y1 <= y0:
        raise ValueError("ROI must have nonzero area")
    return {"x": x0, "y": y0, "width": x1 - x0, "height": y1 - y0,
            "image_width": width, "image_height": height}


def save_preview_roi(path, roi, camera_serial, profile):
    """Save a traceable pixel ROI; never imply direct indexing into unorganized PLY."""
    if not camera_serial or not profile:
        raise ValueError("camera serial and profile are required")
    rect = normalize_rect(roi["x"], roi["y"], roi["x"] + roi["width"],
                          roi["y"] + roi["height"], roi["image_width"], roi["image_height"])
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise FileExistsError(target)
    document = {"schema_version": 1, "status": "preview_only_mapping_unverified",
                "coordinate_system": "raw_2d_image_pixels", "camera_serial": camera_serial,
                "profile": profile, "roi": rect,
                "note": "Do not crop PLY by pixel indices; verify SDK 2D-to-depth mapping first."}
    temporary = target.with_name(target.name + ".tmp")
    with temporary.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)
        stream.flush()
        os.fsync(stream.fileno())
    try:
        os.link(temporary, target)  # atomic, fails instead of overwriting an existing preset
    finally:
        temporary.unlink(missing_ok=True)
    return target


def fit_cloud_bounds_mm(points_m):
    """Axis-aligned camera XYZ bounds from finite points in a ROS cloud (meters)."""
    import numpy as np
    points = np.asarray(points_m, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("expected Nx3 point cloud")
    valid = points[np.isfinite(points).all(axis=1)]
    if not len(valid):
        raise ValueError("no finite 3D points")
    lower = valid.min(axis=0) * 1000.0
    upper = valid.max(axis=0) * 1000.0
    return {axis: [float(lower[i]), float(upper[i])] for i, axis in enumerate("xyz")}


def sample_preview_points(points, limit=120000):
    """Uniformly sample saved PLY vertices for display; never alter the raw data."""
    import numpy as np
    cloud = np.asarray(points)
    if cloud.ndim != 2 or cloud.shape[1] != 3 or limit < 1:
        raise ValueError("expected Nx3 points and a positive display limit")
    if len(cloud) <= limit:
        return cloud
    indices = np.random.default_rng(0).choice(len(cloud), size=limit, replace=False)
    return cloud[indices]


def adjust_bounds_mm(bounds, axis, bound_index, delta_mm):
    if axis not in "xyz" or bound_index not in (0, 1) or not math.isfinite(delta_mm):
        raise ValueError("invalid ROI adjustment")
    result = {key: list(bounds[key]) for key in "xyz"}
    result[axis][bound_index] += delta_mm
    if result[axis][0] > result[axis][1]:
        raise ValueError("ROI minimum cannot exceed maximum")
    return result


def filter_cloud_m(points_m, bounds_mm):
    """Return camera-frame points inside an XYZ box expressed in millimeters."""
    import numpy as np
    points = np.asarray(points_m, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("expected Nx3 point cloud")
    mask = np.isfinite(points).all(axis=1)
    for index, axis in enumerate("xyz"):
        lower, upper = bounds_mm[axis]
        if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
            raise ValueError("invalid 3D ROI bounds")
        mask &= (points[:, index] * 1000.0 >= lower) & (points[:, index] * 1000.0 <= upper)
    return points[mask]


def save_3d_roi(path, bounds_mm, camera_serial, profile):
    """Store camera-frame mm bounds for future full-resolution PLY processing."""
    if not camera_serial or not profile:
        raise ValueError("camera serial and profile are required")
    for axis in "xyz":
        lower, upper = bounds_mm[axis]
        if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
            raise ValueError("invalid 3D ROI bounds")
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    document = {"schema_version": 1, "status": "selected_not_algorithm_validated",
                "coordinate_system": "camera", "unit": "mm", "camera_serial": camera_serial,
                "profile": profile,
                "bounds_mm": {axis: {"min": float(bounds_mm[axis][0]), "max": float(bounds_mm[axis][1])}
                              for axis in "xyz"},
                "note": "Preview may be downsampled; apply this box to the full raw PLY before seam extraction."}
    temporary = target.with_name(target.name + ".tmp")
    with temporary.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)
        stream.flush()
        os.fsync(stream.fileno())
    try:
        os.link(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


def load_3d_roi(path, camera_serial, profile):
    """Accept only a matching, explicitly selected camera-frame millimeter box."""
    with Path(path).expanduser().open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or document.get("schema_version") != 1:
        raise ValueError("unsupported ROI schema")
    if (document.get("status") != "selected_not_algorithm_validated" or
        document.get("coordinate_system") != "camera" or document.get("unit") != "mm"):
        raise ValueError("ROI must be a selected camera-frame mm 3D box")
    if document.get("camera_serial") != camera_serial or document.get("profile") != profile:
        raise ValueError("ROI camera serial or profile does not match this capture")
    raw = document.get("bounds_mm")
    if not isinstance(raw, dict) or set(raw) != set("xyz"):
        raise ValueError("ROI must contain x, y and z bounds")
    bounds = {}
    for axis in "xyz":
        value = raw[axis]
        if not isinstance(value, dict) or set(value) != {"min", "max"}:
            raise ValueError(f"invalid {axis} ROI bounds")
        lower, upper = value["min"], value["max"]
        if (type(lower) not in (int, float) or type(upper) not in (int, float) or
            not math.isfinite(lower) or not math.isfinite(upper) or lower > upper):
            raise ValueError(f"invalid {axis} ROI limits")
        bounds[axis] = (float(lower), float(upper))
    return bounds


def crop_ascii_xyz_ply(source, target, bounds_mm):
    """Stream a full SDK ASCII XYZ PLY into a non-overwriting, atomic ROI PLY."""
    source, target = Path(source), Path(target)
    header = []
    vertex_count = None
    properties = []
    with source.open(encoding="ascii") as stream:
        if stream.readline().strip() != "ply":
            raise ValueError("source is not PLY")
        header.append("ply\n")
        for line in stream:
            header.append(line)
            if line.startswith("format ") and line.strip() != "format ascii 1.0":
                raise ValueError("only ASCII PLY is supported")
            if line.startswith("element vertex "):
                vertex_count = int(line.split()[2])
            elif line.startswith("element ") and not line.startswith("element vertex "):
                raise ValueError("PLY with non-vertex elements is not supported")
            elif line.startswith("property "):
                properties.append(line.split()[-1])
            if line.strip() == "end_header":
                break
        else:
            raise ValueError("PLY header is incomplete")
        if vertex_count is None or properties != ["x", "y", "z"]:
            raise ValueError("expected SDK XYZ-only PLY")
        selected = 0
        seen = 0
        for line in stream:
            if not line.strip():
                continue
            seen += 1
            values = line.split()
            if len(values) != 3:
                raise ValueError("invalid XYZ PLY row")
            point = [float(value) for value in values]
            if all(math.isfinite(value) and bounds_mm[axis][0] <= value <= bounds_mm[axis][1]
                   for axis, value in zip("xyz", point)):
                selected += 1
        if seen != vertex_count:
            raise ValueError("PLY vertex count does not match file")
    if selected == 0:
        raise EmptyROI("ROI 内无有效点，已保留原始 PLY")
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + ".tmp")
    try:
        with temporary.open("x", encoding="ascii") as output:
            for line in header:
                output.write(f"element vertex {selected}\n" if line.startswith("element vertex ") else line)
            with source.open(encoding="ascii") as stream:
                for line in stream:
                    if line.strip() == "end_header":
                        break
                for line in stream:
                    if not line.strip():
                        continue
                    point = [float(value) for value in line.split()]
                    if all(math.isfinite(value) and bounds_mm[axis][0] <= value <= bounds_mm[axis][1]
                           for axis, value in zip("xyz", point)):
                        output.write(line)
            output.flush()
            os.fsync(output.fileno())
        os.link(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)
    return selected
