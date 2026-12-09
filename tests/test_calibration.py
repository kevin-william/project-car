import json

import cv2
import numpy as np
import pytest

from mapping.calibration import CalibrationError, calibrate, fit_calibration, load_calibration, make_detector
from mapping.video import Frame, Session


BOARD = {
    "dictionary": "DICT_4X4_50", "squares_x": 7, "squares_y": 5,
    "square_m": 0.03, "marker_m": 0.022,
}


def test_recovers_projected_intrinsics():
    board, _ = make_detector(BOARD)
    points = board.getChessboardCorners()
    intrinsics = np.array([[800., 0., 320.], [0., 780., 240.], [0., 0., 1.]])
    views = [
        ([.10, -.20, .05], [-.10, -.06, .7]),
        ([-.28, .15, .10], [-.09, -.05, .6]),
        ([.26, .19, -.15], [-.06, -.03, .65]),
        ([-.17, -.24, -.10], [-.13, -.02, .75]),
        ([.15, .26, .08], [-.04, -.09, .57]),
        ([.10, -.30, .16], [-.16, -.04, .77]),
    ]
    pixels = [
        cv2.projectPoints(points, np.array(rotation), np.array(translation), intrinsics, None)[0]
        for rotation, translation in views
    ]
    result = fit_calibration([points] * len(views), pixels, (640, 480))
    assert [result[key] for key in ("fx", "fy", "cx", "cy")] == pytest.approx(
        [800, 780, 320, 240], abs=0.1
    )
    assert result["rms_px"] < 0.01


def test_charuco_detection_and_invalid_board():
    board, detector = make_detector(BOARD)
    image = board.generateImage((740, 540), marginSize=20)
    corners, ids, *_ = detector.detectBoard(image)
    assert len(corners) == len(ids) == 24
    with pytest.raises(CalibrationError):
        make_detector({**BOARD, "marker_m": 0.04})


def test_rejects_target_without_corners_and_mixed_sizes(tmp_path):
    spec = tmp_path / "board.json"
    spec.write_text(json.dumps(BOARD))
    session = Session(tmp_path / "session")
    session.save(Frame(np.zeros((60, 64, 3), dtype=np.uint8), 0))
    output = tmp_path / "calibration.json"
    with pytest.raises(CalibrationError, match="five"):
        calibrate(session.path, spec, output)
    other = Session(tmp_path / "other")
    other.save(Frame(np.zeros((65, 64, 3), dtype=np.uint8), 1))
    (session.path / "images/000002.jpg").write_bytes(
        (other.path / "images/000001.jpg").read_bytes()
    )
    second = {**other.frames[0], "file": "images/000002.jpg", "seq": 2}
    (session.path / "session.json").write_text(
        json.dumps({"version": 1, "frames": [*session.frames, second]})
    )
    with pytest.raises(CalibrationError, match="mixed dimensions"):
        calibrate(session.path, spec, output)
    assert not output.exists()


def test_reads_only_compatible_calibration(tmp_path):
    path = tmp_path / "calibration.json"
    calibration = {
        "version": 1, "width": 640, "height": 480, "fx": 700, "fy": 700,
        "cx": 320, "cy": 240, "k1": 0, "k2": 0, "p1": 0, "p2": 0, "rms_px": 0.2,
    }
    path.write_text(json.dumps(calibration))
    assert load_calibration(path, (640, 480)) == calibration
    with pytest.raises(CalibrationError, match="dimensions"):
        load_calibration(path, (320, 240))
    path.write_text(json.dumps({**calibration, "fx": float("nan")}))
    with pytest.raises(CalibrationError, match="finite"):
        load_calibration(path, (640, 480))
