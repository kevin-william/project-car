import os
from pathlib import Path

import pytest

from mapping.cuda import Colmap, ColmapError, check_cuda, run_command


def test_rejects_build_without_cuda():
    colmap = Colmap(Path("colmap.exe"), runner=lambda *args, **kwargs: "COLMAP without CUDA")
    with pytest.raises(ColmapError, match="compiled with CUDA"):
        colmap.require_cuda()


def test_rejects_missing_requested_gpu(monkeypatch):
    monkeypatch.setattr("mapping.cuda.shutil.which", lambda _: "nvidia-smi.exe")

    def fake(arguments, **kwargs):
        return "COLMAP 4.2.1 with CUDA" if arguments[1] == "help" else "0, NVIDIA RTX 3050"

    with pytest.raises(ColmapError, match="device 1"):
        Colmap(Path("colmap.exe"), gpu=1, runner=fake).require_cuda()


def test_process_timeout_and_failure():
    import sys

    with pytest.raises(ColmapError, match="timed out"):
        run_command([sys.executable, "-c", "import time; time.sleep(3)"], timeout=0.05)
    with pytest.raises(ColmapError, match="exited 2"):
        run_command([sys.executable, "-c", "raise SystemExit(2)"])


@pytest.mark.cuda
def test_cuda_reconstruction():
    if not os.environ.get("MAPPING_COLMAP") or not os.environ.get("MAPPING_CUDA_FIXTURE"):
        pytest.skip("Set MAPPING_COLMAP and MAPPING_CUDA_FIXTURE for the hardware proof.")
    result = check_cuda(
        Colmap(Path(os.environ["MAPPING_COLMAP"])),
        Path(os.environ["MAPPING_CUDA_FIXTURE"]),
    )
    assert result["vertices"] > 0
    assert "NVIDIA" in result["gpu"]
