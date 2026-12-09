"""Densify a CUDA sparse reconstruction and publish a validated PLY."""

import json
import re
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from plyfile import PlyData

from .cuda import Colmap, ColmapError
from .sparse import model_counts, session_images


def read_cloud(path: Path):
    try:
        cloud = PlyData.read(path, mmap=False)
        vertices = cloud["vertex"].data
        if not len(vertices) or any(not np.isfinite(vertices[axis]).all() for axis in "xyz"):
            raise ColmapError("PLY must contain finite vertices.")
        return cloud
    except (ValueError, KeyError, OSError) as error:
        raise ColmapError(f"Invalid PLY: {error}") from error


def reconstruct_dense(colmap: Colmap, work: Path, session: Path | None = None, *, max_size=1600):
    if max_size < 2:
        raise ColmapError("Maximum image size must be at least 2 pixels.")
    version, gpu = colmap.require_cuda()
    sparse_report = json.loads((work / "sparse.json").read_text(encoding="utf-8"))
    if sparse_report.get("backend") != "CUDA" or sparse_report.get("version") != version:
        raise ColmapError("A sparse reconstruction from this COLMAP CUDA build is required.")
    images, model = work / "images", work / "sparse/selected"
    registered, points = model_counts(model)
    if registered < 3 or points == 0:
        raise ColmapError("Sparse model cannot be densified.")
    if session is not None:
        entries, _ = session_images(session)
        if len(entries) != sparse_report["input_count"] or any(
            entry.read_bytes() != (images / entry.name).read_bytes() for entry in entries
        ):
            raise ColmapError("The session does not match the sparse reconstruction.")
    with Image.open(next(images.glob("*.jpg"))) as image:
        first_size = min(max_size, max(image.size))
    output = work / "dense"
    output.mkdir(exist_ok=True)
    destination = output / "raw.ply"
    if destination.exists():
        raise FileExistsError(destination)

    for attempt, size in enumerate((first_size, max(1, min(800, first_size // 2))), 1):
        with tempfile.TemporaryDirectory(prefix="dense-", dir=output) as staging:
            directory = Path(staging)
            colmap.run(
                "image_undistorter", "--image_path", images, "--input_path", model,
                "--output_path", directory, "--max_image_size", str(size),
            )
            try:
                log = colmap.run(
                    "patch_match_stereo", "--workspace_path", directory,
                    "--PatchMatchStereo.gpu_index", str(colmap.gpu),
                    "--PatchMatchStereo.geom_consistency", "1", timeout=3600,
                )
            except ColmapError as error:
                (output / f"attempt-{attempt}.log").write_text(str(error), encoding="utf-8")
                if attempt == 1 and re.search(r"out of memory|cudaErrorMemoryAllocation", str(error), re.I):
                    continue
                raise
            (output / f"attempt-{attempt}.log").write_text(log, encoding="utf-8")
            if "cudacc.cc" not in log or "Writing geometric output" not in log:
                raise ColmapError("PatchMatch logs did not confirm CUDA geometric depth.")
            candidate = directory / "fused.ply"
            colmap.run(
                "stereo_fusion", "--workspace_path", directory, "--input_type", "geometric",
                "--output_path", candidate, timeout=900,
            )
            count = len(read_cloud(candidate)["vertex"].data)
            report = {"version": version, "gpu": gpu, "backend": "CUDA",
                      "vertices": count, "max_image_size": size}
            (output / "dense.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            candidate.rename(destination)
            return report
