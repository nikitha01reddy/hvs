"""Vegetation detection + ground projection (pure CV, no ROS imports).

Detection: Excess-Green index (ExG = 2g - r - b) combined with an HSV green
mask, morphological cleanup and contour filtering. This is a lightweight
classical pipeline chosen to run in real time on the Raspberry Pi 4 CPU
(no GPU assumed); the heuristic `confidence` combines greenness and size
and is an UNVERIFIED classification — the spray chain never acts on it
without the full interlock set (hvs_safety).

Ground projection: pinhole flat-ground model. Given the camera's height,
downward pitch and intrinsics, a pixel on the ground maps to an (x, y)
point in base_link. Valid only for targets on flat ground (substation
gravel) — targets projecting behind the camera or beyond max range are
rejected.

Unit tests: hvs_ws/src/hvs_vegetation/test/test_detector.py (synthetic
images, no hardware needed).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


@dataclass
class Detection:
    cx: float            # pixel centroid
    cy: float
    area_px: float
    confidence: float    # 0..1 heuristic
    ground_x: Optional[float] = None   # metres in base_link (forward)
    ground_y: Optional[float] = None   # metres in base_link (left)


@dataclass
class CameraGroundModel:
    """Flat-ground pinhole projection for the forward-looking camera."""
    fx: float = 500.0
    fy: float = 500.0
    cx: float = 320.0
    cy: float = 240.0
    camera_height_m: float = 0.35      # lens height above ground
    camera_pitch_rad: float = 0.45     # downward tilt (+ = looking down)
    camera_forward_m: float = 0.20     # lens position ahead of base_link
    max_range_m: float = 3.0

    def pixel_to_ground(self, px: float, py: float):
        """Pixel -> (x forward, y left) in base_link, or None if invalid."""
        # ray in camera frame (z forward, x right, y down)
        xr = (px - self.cx) / self.fx
        yr = (py - self.cy) / self.fy
        # rotate by pitch about camera x-axis into a level frame
        cp, sp = math.cos(self.camera_pitch_rad), math.sin(self.camera_pitch_rad)
        dz = cp - yr * (-sp)     # level-forward component
        dy_down = sp + yr * cp   # level-down component
        if dy_down <= 1e-6:      # ray does not hit the ground ahead
            return None
        scale = self.camera_height_m / dy_down
        forward = dz * scale + self.camera_forward_m
        left = -xr * scale
        if forward <= 0.0 or forward > self.max_range_m:
            return None
        return forward, left


@dataclass
class DetectorConfig:
    exg_threshold: int = 20            # on 0..255-normalised ExG
    hsv_lower: tuple = (30, 60, 40)
    hsv_upper: tuple = (90, 255, 255)
    min_area_px: float = 400.0
    max_area_fraction: float = 0.5     # reject image-filling blobs
    morph_kernel: int = 5
    max_targets: int = 8


def vegetation_mask(bgr: np.ndarray, cfg: DetectorConfig) -> np.ndarray:
    """Binary vegetation mask (uint8 0/255)."""
    if cv2 is None:
        raise RuntimeError("OpenCV (python3-opencv) is required")
    b, g, r = cv2.split(bgr.astype(np.int32))
    exg = 2 * g - r - b                         # -510..510
    exg = np.clip((exg + 510) * 255 // 1020, 0, 255).astype(np.uint8)
    _, exg_mask = cv2.threshold(exg, 128 + cfg.exg_threshold, 255, cv2.THRESH_BINARY)

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hsv_mask = cv2.inRange(hsv, np.array(cfg.hsv_lower), np.array(cfg.hsv_upper))

    mask = cv2.bitwise_and(exg_mask, hsv_mask)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                  (cfg.morph_kernel, cfg.morph_kernel))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def detect(bgr: np.ndarray, cfg: DetectorConfig,
           ground: Optional[CameraGroundModel] = None) -> List[Detection]:
    mask = vegetation_mask(bgr, cfg)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    img_area = float(bgr.shape[0] * bgr.shape[1])
    dets: List[Detection] = []
    for c in contours:
        area = float(cv2.contourArea(c))
        if area < cfg.min_area_px or area > img_area * cfg.max_area_fraction:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
        # heuristic confidence: solidity x normalised size
        hull = cv2.convexHull(c)
        hull_area = max(1.0, float(cv2.contourArea(hull)))
        solidity = min(1.0, area / hull_area)
        size_score = min(1.0, area / (cfg.min_area_px * 10.0))
        conf = round(0.5 * solidity + 0.5 * size_score, 3)
        det = Detection(cx=cx, cy=cy, area_px=area, confidence=conf)
        if ground is not None:
            pt = ground.pixel_to_ground(cx, cy)
            if pt is not None:
                det.ground_x, det.ground_y = round(pt[0], 3), round(pt[1], 3)
        dets.append(det)
    dets.sort(key=lambda d: d.area_px, reverse=True)
    return dets[:cfg.max_targets]


def in_spray_zone(x: float, y: float, zone: dict) -> bool:
    """Rectangular spray zone in base_link: the area the hooded nozzle covers."""
    return (zone["x_min"] <= x <= zone["x_max"] and
            zone["y_min"] <= y <= zone["y_max"])
