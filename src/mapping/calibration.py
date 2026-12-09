"""Calibrate a pinhole camera using ChArUco observations."""

import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


PARAMETERS = ("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2")


class CalibrationError(ValueError):
    """Calibration inputs or results do not satisfy the camera contract."""


def load_calibration(path: Path, size: tuple[int, int]):
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("version") != 1 or (data.get("width"), data.get("height")) != size:
        raise CalibrationError("Calibration version or image dimensions do not match.")
    values = [data.get(key) for key in (*PARAMETERS, "rms_px")]
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
        raise CalibrationError("Calibration parameters must be finite numbers.")
    if data["fx"] <= 0 or data["fy"] <= 0 or data["rms_px"] < 0:
        raise CalibrationError("Invalid focal length or reprojection error.")
    return data


def make_detector(spec):
    dictionary_id = getattr(cv2.aruco, spec["dictionary"], None)
    dimensions = (spec["squares_x"], spec["squares_y"])
    square, marker = spec["square_m"], spec["marker_m"]
    if (
        not isinstance(dictionary_id, int)
        or any(type(value) is not int or value < 3 for value in dimensions)
        or any(type(value) not in (int, float) or not math.isfinite(value)
               for value in (square, marker))
        or not 0 < marker < square
    ):
        raise CalibrationError("Invalid ChArUco board dimensions or dictionary.")
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    board = cv2.aruco.CharucoBoard(dimensions, square, marker, dictionary)
    return board, cv2.aruco.CharucoDetector(board)


def fit_calibration(object_points, image_points, size):
    if len(object_points) < 5:
        raise CalibrationError("At least five usable target views are required.")
    rms, matrix, distortion, *_ = cv2.calibrateCamera(
        object_points, image_points, size, None, None, flags=cv2.CALIB_FIX_K3,
    )
    values = [matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2],
              *distortion.ravel()[:4]]
    if not np.isfinite([*values, rms]).all() or min(values[:2]) <= 0:
        raise CalibrationError("Calibration produced invalid parameters.")
    return {
        "version": 1, "width": size[0], "height": size[1],
        **dict(zip(PARAMETERS, map(float, values), strict=True)), "rms_px": float(rms),
    }


def calibrate(session: Path, board_path: Path, output: Path):
    board, detector = make_detector(json.loads(board_path.read_text(encoding="utf-8")))
    manifest = json.loads((session / "session.json").read_text(encoding="utf-8"))
    if manifest.get("version") != 1:
        raise CalibrationError("Unsupported capture session version.")
    object_points, image_points = [], []
    size = None
    for record in manifest["frames"]:
        image_path = (session / record["file"]).resolve()
        if not image_path.is_relative_to((session / "images").resolve()):
            raise CalibrationError("Frame path is outside the session images directory.")
        with Image.open(image_path) as image:
            if image.size != (record["width"], record["height"]):
                raise CalibrationError("Frame dimensions do not match the manifest.")
            if size is not None and image.size != size:
                raise CalibrationError("Calibration frames have mixed dimensions.")
            size = image.size
            corners, ids, *_ = detector.detectBoard(np.asarray(image.convert("L")))
        if ids is not None and len(ids) >= 6 and not board.checkCharucoCornersCollinear(ids):
            objects, pixels = board.matchImagePoints(corners, ids)
            object_points.append(objects)
            image_points.append(pixels)
    if size is None:
        raise CalibrationError("Calibration session has no images.")
    result = fit_calibration(object_points, image_points, size)
    with output.open("x", encoding="utf-8") as target:
        json.dump(result, target, indent=2)
        target.write("\n")
    return result
