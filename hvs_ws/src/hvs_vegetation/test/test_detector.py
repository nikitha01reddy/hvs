"""Unit tests for vegetation detection + ground projection (no ROS).

Ground-projection tests are pure math; detection tests need OpenCV and are
skipped automatically where it is not installed.
"""
import math

import numpy as np
import pytest

from hvs_vegetation.detector import (CameraGroundModel, DetectorConfig,
                                     in_spray_zone)

ZONE = {"x_min": 0.30, "x_max": 0.70, "y_min": -0.20, "y_max": 0.20}


# ------------------------- ground projection ----------------------------
def test_principal_ray_hits_expected_ground_point():
    g = CameraGroundModel(fx=500, fy=500, cx=320, cy=240,
                          camera_height_m=0.35, camera_pitch_rad=0.45,
                          camera_forward_m=0.20, max_range_m=5.0)
    pt = g.pixel_to_ground(320, 240)   # image centre = principal ray
    assert pt is not None
    x, y = pt
    assert y == pytest.approx(0.0, abs=1e-6)
    # principal ray: ground distance = h / tan(pitch) + forward offset
    assert x == pytest.approx(0.35 / math.tan(0.45) + 0.20, rel=1e-6)


def test_lower_pixels_are_closer():
    g = CameraGroundModel(camera_height_m=0.35, camera_pitch_rad=0.45)
    near = g.pixel_to_ground(320, 400)   # lower in image
    far = g.pixel_to_ground(320, 100)    # higher in image
    assert near is not None
    assert near[0] < (far[0] if far else float("inf"))


def test_sky_pixels_rejected():
    g = CameraGroundModel(camera_height_m=0.35, camera_pitch_rad=0.1,
                          max_range_m=3.0)
    # a pixel far above the horizon must not project to ground
    assert g.pixel_to_ground(320, 0) is None


def test_left_right_sign_convention():
    g = CameraGroundModel()
    left_pt = g.pixel_to_ground(100, 300)    # left side of image
    right_pt = g.pixel_to_ground(540, 300)
    assert left_pt[1] > 0        # y positive = left (REP-103)
    assert right_pt[1] < 0


def test_spray_zone():
    assert in_spray_zone(0.5, 0.0, ZONE)
    assert not in_spray_zone(1.0, 0.0, ZONE)
    assert not in_spray_zone(0.5, 0.35, ZONE)


# ----------------------------- detection --------------------------------
def _synthetic_scene():
    cv2 = pytest.importorskip("cv2")
    img = np.full((480, 640, 3), (120, 110, 100), dtype=np.uint8)  # grey gravel
    cv2.circle(img, (200, 380), 40, (40, 180, 40), -1)   # green weed, low in frame
    cv2.rectangle(img, (480, 100), (560, 160), (30, 30, 200), -1)  # red object
    return cv2, img


def test_detects_green_blob_only():
    pytest.importorskip("cv2")
    from hvs_vegetation.detector import detect
    _, img = _synthetic_scene()
    dets = detect(img, DetectorConfig(min_area_px=300.0), CameraGroundModel())
    assert len(dets) == 1
    d = dets[0]
    assert abs(d.cx - 200) < 10 and abs(d.cy - 380) < 10
    assert d.confidence > 0.3
    assert d.ground_x is not None and d.ground_x > 0
    assert d.ground_y is not None and d.ground_y > 0   # left half -> y > 0


def test_no_false_positive_on_bare_scene():
    cv2 = pytest.importorskip("cv2")
    from hvs_vegetation.detector import detect
    img = np.full((480, 640, 3), (120, 110, 100), dtype=np.uint8)
    assert detect(img, DetectorConfig()) == []


def test_small_blobs_filtered():
    cv2 = pytest.importorskip("cv2")
    from hvs_vegetation.detector import detect
    img = np.full((480, 640, 3), (120, 110, 100), dtype=np.uint8)
    cv2.circle(img, (300, 300), 5, (40, 180, 40), -1)   # tiny speck
    assert detect(img, DetectorConfig(min_area_px=400.0)) == []
