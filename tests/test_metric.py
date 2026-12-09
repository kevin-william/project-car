import json

import numpy as np
import pytest
from plyfile import PlyData, PlyElement

from mapping.dense import read_cloud
from mapping.metric import align, metric_transform


ANCHORS = {
    "origin": [1, 2, 3], "x_mark": [1, 4, 3], "floor_mark": [-2, 2, 3],
    "x_distance_m": 4,
}


def test_alignment_preserves_colors_and_rotates_normals(tmp_path):
    dense = tmp_path / "dense"
    dense.mkdir()
    coordinates = [(1, 2, 3), (1, 4, 3), (-2, 2, 3), (-1, 3, 5)]
    fields = [(key, "f4") for key in ("x", "y", "z", "nx", "ny", "nz")]
    points = np.array([(*xyz, 1, 0, 0, 123) for xyz in coordinates],
                      dtype=[*fields, ("red", "u1")])
    PlyData([PlyElement.describe(points, "vertex")]).write(dense / "raw.ply")
    anchors = tmp_path / "anchors.json"
    anchors.write_text(json.dumps(ANCHORS))
    result = align(tmp_path, anchors)
    vertices = read_cloud(tmp_path / "metric/map.ply")["vertex"].data
    xyz = np.column_stack([vertices[key] for key in "xyz"])
    np.testing.assert_allclose(xyz, [[0, 0, 0], [4, 0, 0], [0, 6, 0], [2, 4, 4]])
    assert np.linalg.norm(xyz[3] - xyz[0]) == pytest.approx(6)
    assert np.all(vertices["red"] == 123) and np.all(vertices["ny"] == -1)
    rotation = np.array(result["rotation"])
    np.testing.assert_allclose(rotation @ rotation.T, np.eye(3))
    assert np.linalg.det(rotation) == pytest.approx(1)
    np.testing.assert_allclose(
        result["scale"] * rotation @ coordinates[3] + result["translation"], xyz[3]
    )
    with pytest.raises(FileExistsError):
        align(tmp_path, anchors)


@pytest.mark.parametrize("invalid", [
    {"x_distance_m": 0}, {"x_distance_m": float("inf")},
    {"x_mark": [1, 2, 3]}, {"floor_mark": [1, 6, 3]},
    {"origin": [float("nan"), 0, 0]},
])
def test_rejects_invalid_anchors(invalid):
    with pytest.raises(ValueError):
        metric_transform({**ANCHORS, **invalid})
