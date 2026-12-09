"""Run and verify the CUDA-enabled COLMAP pipeline."""

import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path


class ColmapError(RuntimeError):
    """COLMAP failed or CUDA execution could not be established."""


def run_command(arguments, *, timeout=300):
    try:
        result = subprocess.run(
            list(map(str, arguments)), capture_output=True, text=True,
            encoding="utf-8", errors="replace", timeout=timeout, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ColmapError(f"Could not run {arguments[0]}: {error}") from error
    output = result.stdout + result.stderr
    if result.returncode:
        raise ColmapError(f"{arguments[0]} exited {result.returncode}: {output.strip()}")
    return output


class Colmap:
    def __init__(self, executable: Path, gpu: int = 0, runner=run_command):
        self.executable = executable.resolve()
        self.gpu = gpu
        self.runner = runner

    def run(self, stage, *options, timeout=300):
        start = time.monotonic()
        try:
            return self.runner([self.executable, stage, *options], timeout=timeout)
        except ColmapError as error:
            raise ColmapError(f"{stage} failed: {error}") from error
        finally:
            print(f"COLMAP {stage}: {time.monotonic() - start:.2f}s")

    def require_cuda(self):
        banner = self.run("help")
        if not re.search(r"\bwith CUDA\b", banner, re.IGNORECASE):
            raise ColmapError("Use a COLMAP build compiled with CUDA.")
        executable = shutil.which("nvidia-smi")
        if executable is None:
            raise ColmapError("nvidia-smi unavailable. Install the NVIDIA driver.")
        devices = self.runner([
            executable, "--query-gpu=index,name", "--format=csv,noheader"
        ], timeout=15)
        for line in devices.splitlines():
            index, _, name = line.partition(",")
            if index.strip() == str(self.gpu) and name.strip():
                return banner.splitlines()[0], name.strip()
        raise ColmapError(f"NVIDIA device {self.gpu} was not found.")

    def extract(self, database, images):
        return self.run(
            "feature_extractor", "--database_path", database, "--image_path", images,
            "--ImageReader.single_camera", "1", "--FeatureExtraction.use_gpu", "1",
            "--FeatureExtraction.gpu_index", str(self.gpu),
        )

    def match(self, database):
        return self.run(
            "sequential_matcher", "--database_path", database,
            "--FeatureMatching.use_gpu", "1", "--FeatureMatching.gpu_index", str(self.gpu),
        )


def ply_vertex_count(path: Path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ColmapError("Invalid PLY signature.")
        count = 0
        for _ in range(1000):
            line = stream.readline(4096).strip()
            if line == b"end_header":
                if count <= 0 or not stream.read(1):
                    raise ColmapError("PLY has no vertices.")
                return count
            if not line:
                raise ColmapError("Invalid PLY header.")
            if match := re.fullmatch(rb"element vertex ([0-9]+)", line):
                count = int(match[1])
        raise ColmapError("Invalid PLY header.")


def check_cuda(colmap: Colmap, fixture: Path):
    version, gpu = colmap.require_cuda()
    images = (fixture / "images").resolve()
    if not images.is_dir():
        raise ColmapError("The fixture must contain an images directory.")
    with tempfile.TemporaryDirectory(prefix="mapping-cuda-") as directory:
        work = Path(directory)
        database, sparse, dense = work / "colmap.db", work / "sparse", work / "dense"
        sparse.mkdir()
        logs = [colmap.extract(database, images), colmap.match(database)]
        colmap.run(
            "mapper", "--database_path", database, "--image_path", images,
            "--output_path", sparse,
        )
        models = sorted(path for path in sparse.iterdir() if (path / "images.bin").exists())
        if not models:
            raise ColmapError("The CUDA fixture did not produce a sparse model.")
        colmap.run(
            "image_undistorter", "--image_path", images, "--input_path", models[0],
            "--output_path", dense, "--max_image_size", "480",
        )
        logs.append(colmap.run(
            "patch_match_stereo", "--workspace_path", dense,
            "--PatchMatchStereo.gpu_index", str(colmap.gpu),
            "--PatchMatchStereo.geom_consistency", "1",
            timeout=900,
        ))
        expected = ("SIFT GPU feature extractor", "SIFT GPU feature matcher", "PatchMatch")
        if any(message.lower() not in output.lower() for message, output in zip(expected, logs)):
            raise ColmapError("COLMAP logs did not confirm GPU extraction, matching and stereo.")
        candidate = dense / "fused.ply"
        colmap.run(
            "stereo_fusion", "--workspace_path", dense,
            "--input_type", "geometric", "--output_path", candidate,
        )
        for output in logs:
            print(output)
        return {"version": version, "gpu": gpu, "vertices": ply_vertex_count(candidate)}


def executable_default():
    return Path(os.environ.get("MAPPING_COLMAP") or shutil.which("colmap") or "colmap.exe")
