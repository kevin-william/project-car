import argparse
import queue
import sys
import threading
from pathlib import Path

import av
import cv2

from .calibration import calibrate
from .cuda import Colmap, ColmapError, check_cuda, executable_default
from .dense import reconstruct_dense
from .metric import align
from .sparse import reconstruct_sparse
from .video import CaptureError, LiveCapture, Session, capture_file, is_live


def _capture_live(source: str, session: Session):
    commands = queue.Queue()

    def read_commands():
        for line in sys.stdin:
            command = line.strip().lower()
            commands.put(command)
            if command == "q":
                return
        commands.put("q")

    print("Press Enter to save the latest frame or q and Enter to finish.", flush=True)
    with LiveCapture(source) as reader:
        threading.Thread(target=read_commands, daemon=True).start()
        while True:
            reader.check()
            try:
                command = commands.get(timeout=0.1)
            except queue.Empty:
                continue
            if command == "q":
                reader.check()
                return
            if command != "":
                continue
            frame = reader.current()
            if frame is None:
                print("No fresh frame available.", file=sys.stderr)
                continue
            session.save(frame)
            print(f"Saved frame {len(session.frames)}.", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="mapping")
    subcommands = parser.add_subparsers(dest="command", required=True)
    capture = subcommands.add_parser("capture", help="Capture frames from live video or MP4")
    capture.add_argument("source")
    capture.add_argument("--session", type=Path, required=True)
    capture.add_argument("--interval-s", type=float, default=1.0)
    calibration = subcommands.add_parser("calibrate", help="Calibrate from a ChArUco capture")
    calibration.add_argument("--session", type=Path, required=True)
    calibration.add_argument("--board", type=Path, required=True)
    calibration.add_argument("--output", type=Path, required=True)
    cuda = subcommands.add_parser("check-cuda", help="Verify COLMAP on an NVIDIA GPU")
    cuda.add_argument("--colmap", type=Path, default=executable_default())
    cuda.add_argument("--fixture", type=Path, required=True)
    cuda.add_argument("--gpu", type=int, default=0)
    sparse = subcommands.add_parser("reconstruct-sparse", help="Reconstruct calibrated views")
    sparse.add_argument("--session", type=Path, required=True)
    sparse.add_argument("--calibration", type=Path, required=True)
    sparse.add_argument("--work", type=Path, required=True)
    sparse.add_argument("--colmap", type=Path, default=executable_default())
    sparse.add_argument("--gpu", type=int, default=0)
    dense = subcommands.add_parser("reconstruct-dense", help="Generate a dense PLY with CUDA")
    dense.add_argument("--session", type=Path, required=True)
    dense.add_argument("--work", type=Path, required=True)
    dense.add_argument("--colmap", type=Path, default=executable_default())
    dense.add_argument("--gpu", type=int, default=0)
    dense.add_argument("--max-size", type=int, default=1600)
    metric = subcommands.add_parser("align", help="Align a dense PLY to metric floor references")
    metric.add_argument("--work", type=Path, required=True)
    metric.add_argument("--anchors", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "align":
            print(align(args.work, args.anchors))
            return 0
        if args.command == "reconstruct-dense":
            print(reconstruct_dense(
                Colmap(args.colmap, args.gpu), args.work, args.session, max_size=args.max_size
            ))
            return 0
        if args.command == "reconstruct-sparse":
            print(reconstruct_sparse(
                Colmap(args.colmap, args.gpu), args.session, args.calibration, args.work
            ))
            return 0
        if args.command == "check-cuda":
            print(check_cuda(Colmap(args.colmap, args.gpu), args.fixture))
            return 0
        if args.command == "calibrate":
            result = calibrate(args.session, args.board, args.output)
            print(f"Calibration RMS reprojection error: {result['rms_px']:.3f} px")
            return 0
        session = Session(args.session)
        if is_live(args.source):
            _capture_live(args.source, session)
        else:
            capture_file(args.source, session, args.interval_s)
    except (CaptureError, ColmapError, OSError, av.FFmpegError, cv2.error, ValueError, KeyError, TypeError) as error:
        print(f"{args.command} failed: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Capture interrupted. Confirmed frames remain in the session.", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
