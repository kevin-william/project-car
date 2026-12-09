"""Align a dense reconstruction to three measured floor references."""

import json
import math
import tempfile
from pathlib import Path

import numpy as np

from .dense import read_cloud


def metric_transform(anchors):
    origin, x_mark, floor_mark = (
        np.asarray(anchors[key], dtype=float) for key in ("origin", "x_mark", "floor_mark")
    )
    distance = anchors["x_distance_m"]
    if any(point.shape != (3,) or not np.isfinite(point).all()
           for point in (origin, x_mark, floor_mark)):
        raise ValueError("Each anchor must contain three finite coordinates.")
    if type(distance) not in (int, float) or not math.isfinite(distance) or distance <= 0:
        raise ValueError("The measured distance must be positive and finite.")
    delta_x = x_mark - origin
    delta_floor = floor_mark - origin
    length = np.linalg.norm(delta_x)
    floor_length = np.linalg.norm(delta_floor)
    if not np.isfinite([length, floor_length]).all() or min(length, floor_length) == 0:
        raise ValueError("Floor anchors must be distinct.")
    axis_x = delta_x / length
    axis_z = np.cross(axis_x, delta_floor / floor_length)
    sine = np.linalg.norm(axis_z)
    if sine < 1e-6:
        raise ValueError("Floor anchors must not be collinear.")
    axis_z /= sine
    rotation = np.stack((axis_x, np.cross(axis_z, axis_x), axis_z))
    scale = distance / length
    translation = -scale * (rotation @ origin)
    if not math.isfinite(scale) or scale <= 0 or not np.isfinite(translation).all():
        raise ValueError("The anchors produced an invalid transformation.")
    return scale, rotation, translation


def align(work: Path, anchors_path: Path):
    anchors = json.loads(anchors_path.read_text(encoding="utf-8"))
    scale, rotation, translation = metric_transform(anchors)
    cloud = read_cloud(work / "dense/raw.ply")
    data = cloud["vertex"].data
    xyz = np.column_stack([data[axis] for axis in "xyz"])
    transformed = scale * (xyz @ rotation.T) + translation
    for index, field in enumerate("xyz"):
        data[field] = transformed[:, index]
    for field in "xyz":
        if not np.isfinite(data[field]).all():
            raise ValueError("Metric coordinates exceed the PLY numeric range.")
    normals = ("nx", "ny", "nz")
    if all(field in data.dtype.names for field in normals):
        rotated = np.column_stack([data[field] for field in normals]) @ rotation.T
        for index, field in enumerate(normals):
            data[field] = rotated[:, index]
    report = {"scale": scale, "rotation": rotation.tolist(), "translation": translation.tolist()}
    destination = work / "metric"
    if destination.exists():
        raise FileExistsError(destination)
    with tempfile.TemporaryDirectory(prefix="metric-", dir=work) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        cloud.write(staged / "map.ply")
        (staged / "transform.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        staged.rename(destination)
    return report
