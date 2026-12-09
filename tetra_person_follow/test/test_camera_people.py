import os

import numpy as np
import pytest

from tetra_person_follow.camera_people import (
    Intrinsics, PersonBox, PersonDetector, box_depth, find_model_files, histogram_distance, parse_detections,
    torso_histogram)

COLOR = Intrinsics(600.0, 600.0, 320.0, 240.0, 640, 480)
DEPTH = Intrinsics(150.0, 150.0, 80.0, 60.0, 160, 120)


def test_parse_keeps_only_confident_people():
    raw = np.array([[[[0, 15, 0.9, 0.1, 0.1, 0.4, 0.9], [0, 7, 0.95, 0.1, 0.1, 0.4, 0.9],
                      [0, 15, 0.3, 0.5, 0.1, 0.8, 0.9]]]], dtype=np.float32)
    boxes = parse_detections(raw, 640, 480, 0.5)
    assert len(boxes) == 1 and boxes[0].x1 == pytest.approx(64.0)


def test_box_depth_maps_into_smaller_unaligned_depth():
    depth = np.full((120, 160), 3.0, dtype=np.float32)
    depth[30:90, 60:100] = 1.2  # 가운데 사람
    box = PersonBox(220.0, 40.0, 420.0, 470.0, 0.9)
    assert box_depth(box, COLOR, depth, DEPTH) == pytest.approx(1.2)
    assert box_depth(box, COLOR, np.zeros((120, 160), np.float32), DEPTH) is None


def test_histogram_tells_shirts_apart():
    red = np.zeros((480, 640, 3), np.uint8)
    red[:, :] = (0, 0, 200)
    blue = red.copy()
    blue[:, :] = (200, 0, 0)
    box = PersonBox(200, 50, 440, 470, 0.9)
    hr, hb = torso_histogram(red, box), torso_histogram(blue, box)
    assert histogram_distance(hr, hr) < 0.05 and histogram_distance(hr, hb) > 0.9


def test_missing_model_reports_detail(tmp_path):
    assert find_model_files('', None, str(tmp_path), None) is None
    detector = PersonDetector(None)
    assert not detector.available and detector.detail == 'model_not_found'


MODEL_DIR = os.environ.get('TETRA_PERSON_MODEL_DIR', '')
IMAGE = os.environ.get('TETRA_PERSON_TEST_IMAGE', '')


@pytest.mark.skipif(not (MODEL_DIR and IMAGE), reason='모델·시험 영상이 있을 때만 (TETRA_PERSON_MODEL_DIR, TETRA_PERSON_TEST_IMAGE)')
def test_real_model_finds_people():
    import cv2
    detector = PersonDetector(find_model_files(MODEL_DIR, None, '/nonexistent', None))
    image = cv2.imread(IMAGE)
    assert detector.available and len(detector.detect(image)) >= 1
