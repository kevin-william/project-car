"""Reconstruct a calibrated sparse scene with CUDA feature processing."""

import json
import re
import shutil
from pathlib import Path

from PIL import Image

from .calibration import PARAMETERS, load_calibration
from .cuda import Colmap, ColmapError


def session_images(session: Path):
    data = json.loads((session / "session.json").read_text(encoding="utf-8"))
    frames = data.get("frames")
    if data.get("version") != 1 or not isinstance(frames, list) or len(frames) < 3:
        raise ColmapError("A reconstruction requires at least three captured views.")
    entries = []
    size = (frames[0]["width"], frames[0]["height"])
    for index, record in enumerate(frames, 1):
        name = f"{index:06d}.jpg"
        if record["seq"] != index or record["file"] != f"images/{name}":
            raise ColmapError("Session frame names or ordering are invalid.")
        path = session / "images" / name
        with Image.open(path) as image:
            if image.size != size or image.size != (record["width"], record["height"]):
                raise ColmapError("Frame dimensions do not match the capture session.")
        entries.append(path)
    return entries, size


def model_counts(path: Path):
    for name in ("cameras.txt", "images.txt", "points3D.txt"):
        if not (path / name).is_file():
            raise ColmapError(f"COLMAP model is missing {name}.")
    with (path / "images.txt").open(encoding="utf-8") as stream:
        for line in stream:
            if match := re.search(r"^# Number of images: (\d+)", line):
                count = int(match[1])
                break
        else:
            raise ColmapError("COLMAP model has no registered-image count.")
    with (path / "points3D.txt").open(encoding="utf-8") as stream:
        points = sum(bool(line.strip()) and not line.startswith("#") for line in stream)
    return count, points


def reconstruct_sparse(colmap: Colmap, session: Path, calibration_path: Path, work: Path):
    entries, size = session_images(session)
    calibration = load_calibration(calibration_path, size)
    version, gpu = colmap.require_cuda()
    work.mkdir(parents=True, exist_ok=False)
    images, sparse = work / "images", work / "sparse"
    images.mkdir()
    sparse.mkdir()
    for entry in entries:
        shutil.copyfile(entry, images / entry.name)
    db = work / "colmap.db"
    parameters = ",".join(str(calibration[key]) for key in PARAMETERS)
    stages = [
        ("feature_extractor", "--database_path", db, "--image_path", images,
         "--FeatureExtraction.use_gpu", "1", "--FeatureExtraction.gpu_index", str(colmap.gpu),
         "--ImageReader.single_camera", "1", "--ImageReader.camera_model", "OPENCV",
         "--ImageReader.camera_params", parameters),
        ("sequential_matcher", "--database_path", db, "--FeatureMatching.use_gpu", "1",
         "--FeatureMatching.gpu_index", str(colmap.gpu)),
        ("mapper", "--database_path", db, "--image_path", images, "--output_path", sparse,
         "--Mapper.ba_refine_focal_length", "0", "--Mapper.ba_refine_principal_point", "0",
         "--Mapper.ba_refine_extra_params", "0"),
    ]
    expected_logs = ("SIFT GPU feature extractor", "SIFT GPU feature matcher")
    for index, stage in enumerate(stages):
        output = colmap.run(*stage)
        (work / f"{stage[0]}.log").write_text(output, encoding="utf-8")
        if index < len(expected_logs) and expected_logs[index] not in output:
            raise ColmapError(f"{stage[0]} did not confirm GPU execution.")
    candidates = []
    for model in sorted(sparse.iterdir(), key=lambda p: int(p.name) if p.name.isdecimal() else -1):
        if not model.name.isdecimal() or not (model / "images.bin").is_file():
            continue
        text = sparse / f"text-{model.name}"
        text.mkdir()
        colmap.run("model_converter", "--input_path", model, "--output_path", text,
                   "--output_type", "TXT")
        registered, points = model_counts(text)
        if 3 <= registered <= len(entries) and points > 0:
            candidates.append((registered, -int(model.name), text))
    if not candidates:
        raise ColmapError("No sparse model contains at least three views and triangulated points.")
    registered, _, model = max(candidates)
    model.rename(sparse / "selected")
    report = {
        "version": version, "gpu": gpu, "backend": "CUDA", "registered_count": registered,
        "input_count": len(entries), "registered_ratio": registered / len(entries),
    }
    (work / "sparse.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report
