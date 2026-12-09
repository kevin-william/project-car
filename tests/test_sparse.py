import json
import os
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from mapping.calibration import CalibrationError
from mapping.cuda import Colmap, ColmapError
from mapping.sparse import reconstruct_sparse
from mapping.video import Frame, Session


def create_inputs(tmp_path, fixture=None):
    session = Session(tmp_path / "session")
    files = sorted((fixture / "images").glob("*.JPG")) if fixture else []
    for index, file in enumerate(files or [None] * 3):
        if file:
            with Image.open(file) as source:
                pixels = np.asarray(source.convert("RGB"))[:, :, ::-1]
        else:
            pixels = np.zeros((24, 32, 3), dtype=np.uint8)
        session.save(Frame(pixels, index))
    height, width = pixels.shape[:2]
    calibration = tmp_path / "calibration.json"
    # South Building reference intrinsics, scaled to the fixture image size.
    focal = 2559.68 * width / 3072 if fixture else 28
    calibration.write_text(json.dumps({
        "version": 1, "width": width, "height": height, "fx": focal, "fy": focal,
        "cx": width / 2, "cy": height / 2, "k1": -0.0204997 if fixture else 0,
        "k2": 0, "p1": 0, "p2": 0, "rms_px": 0,
    }))
    return session.path, calibration


class FakeColmap:
    gpu = 0

    def __init__(self, models=(3, 3), *, gpu_logging=True):
        self.models, self.gpu_logging = models, gpu_logging
        self.calls = []

    def require_cuda(self):
        return "COLMAP with CUDA", "NVIDIA"

    def run(self, stage, *args):
        self.calls.append((stage, args))
        if stage == "feature_extractor" and self.gpu_logging:
            return "Creating SIFT GPU feature extractor"
        if stage == "sequential_matcher":
            return "Creating SIFT GPU feature matcher"
        if stage == "mapper":
            directory = args[args.index("--output_path") + 1]
            for index in range(len(self.models)):
                model = directory / str(index)
                model.mkdir()
                (model / "images.bin").touch()
        if stage == "model_converter":
            directory = args[args.index("--output_path") + 1]
            index = int(args[args.index("--input_path") + 1].name)
            (directory / "images.txt").write_text(f"# Number of images: {self.models[index]}\n")
            (directory / "points3D.txt").write_text("1 0 0 0\n")
            (directory / "cameras.txt").write_text(str(index))
        return ""


def test_sparse_enforces_gpu_and_selects_tied_model(tmp_path):
    session, calibration = create_inputs(tmp_path)
    colmap = FakeColmap()
    work = tmp_path / "work"
    result = reconstruct_sparse(colmap, session, calibration, work)
    assert result["registered_ratio"] == 1.0
    assert (work / "sparse/selected/cameras.txt").read_text() == "0"
    extraction, matching, mapper, *_ = colmap.calls
    assert "--FeatureExtraction.use_gpu" in extraction[1]
    assert "--FeatureMatching.use_gpu" in matching[1]
    assert "OPENCV" in extraction[1]
    assert "--Mapper.ba_refine_focal_length" in mapper[1]


def test_sparse_rejects_incompatible_calibration_and_no_model(tmp_path):
    session, calibration = create_inputs(tmp_path)
    work = tmp_path / "work"
    with pytest.raises(ColmapError, match="No sparse model"):
        reconstruct_sparse(FakeColmap((2,)), session, calibration, work)
    with pytest.raises(ColmapError, match="did not confirm GPU"):
        reconstruct_sparse(FakeColmap(gpu_logging=False), session, calibration, tmp_path / "cpu")
    calibration.write_text('{"version": 1, "width": 1, "height": 1}')
    with pytest.raises(CalibrationError, match="dimensions"):
        reconstruct_sparse(FakeColmap(), session, calibration, tmp_path / "incompatible")


@pytest.mark.cuda
def test_sparse_real_cuda(tmp_path):
    if not os.environ.get("MAPPING_COLMAP") or not os.environ.get("MAPPING_CUDA_FIXTURE"):
        pytest.skip("Set COLMAP and the prepared South Building fixture.")
    session, calibration = create_inputs(tmp_path, Path(os.environ["MAPPING_CUDA_FIXTURE"]))
    work = Path(os.environ.get("MAPPING_SPARSE_WORK", tmp_path / "work"))
    report = reconstruct_sparse(Colmap(Path(os.environ["MAPPING_COLMAP"])), session, calibration, work)
    print(report)
    assert report["registered_count"] >= 3
