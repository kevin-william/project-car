import json
import os
from pathlib import Path

import numpy as np
import pytest
from PIL import Image
from plyfile import PlyData, PlyElement

from mapping.cuda import Colmap, ColmapError
from mapping.dense import reconstruct_dense


def fake_work(path):
    model = path / "sparse/selected"
    model.mkdir(parents=True)
    (model / "cameras.txt").touch()
    (model / "images.txt").write_text("# Number of images: 3\n")
    (model / "points3D.txt").write_text("1 1 2 3\n")
    (path / "images").mkdir()
    Image.new("RGB", (60, 40)).save(path / "images/000001.jpg")
    (path / "sparse.json").write_text(json.dumps({"version": "cuda", "backend": "CUDA"}))
    return path


class FakeColmap:
    gpu = 0

    def __init__(self, failure=None, cloud="valid"):
        self.failure, self.cloud = failure, cloud
        self.calls = []

    def require_cuda(self):
        return "cuda", "NVIDIA"

    def run(self, stage, *args, **kwargs):
        self.calls.append((stage, args))
        if stage == "patch_match_stereo":
            if self.failure and sum(name == stage for name, _ in self.calls) == 1:
                raise ColmapError(self.failure)
            return "cudacc.cc Writing geometric output"
        if stage == "stereo_fusion":
            target = args[-1]
            coords = [(1, 2, 3)] if self.cloud == "valid" else [(float("nan"), 0, 0)]
            data = np.array(coords, dtype=[(axis, "f4") for axis in "xyz"])
            PlyData([PlyElement.describe(data, "vertex")]).write(target)
        return ""


def test_memory_retry_uses_cuda_at_lower_resolution(tmp_path):
    work = fake_work(tmp_path / "work")
    colmap = FakeColmap("CUDA out of memory")
    assert reconstruct_dense(colmap, work)["vertices"] == 1
    limits = [args[-1] for stage, args in colmap.calls if stage == "image_undistorter"]
    assert limits == ["60", "30"]
    assert len([args for stage, args in colmap.calls if stage == "patch_match_stereo"]) == 2
    assert (work / "dense/raw.ply").is_file()


@pytest.mark.parametrize("failure,cloud", [("CUDA unavailable", "valid"), (None, "invalid")])
def test_failure_never_promotes_cloud(tmp_path, failure, cloud):
    work = fake_work(tmp_path / "work")
    with pytest.raises(ColmapError):
        reconstruct_dense(FakeColmap(failure, cloud), work)
    assert not (work / "dense/raw.ply").exists()


@pytest.mark.cuda
def test_dense_real_cuda():
    if not os.environ.get("MAPPING_COLMAP") or not os.environ.get("MAPPING_DENSE_WORK"):
        pytest.skip("Set MAPPING_COLMAP and a fresh, CUDA-generated MAPPING_DENSE_WORK.")
    report = reconstruct_dense(
        Colmap(Path(os.environ["MAPPING_COLMAP"])),
        Path(os.environ["MAPPING_DENSE_WORK"]),
        max_size=480,
    )
    print(report)
    assert report["backend"] == "CUDA"
    assert report["vertices"] > 1000
