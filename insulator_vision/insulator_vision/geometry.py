
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from .pylon import PylonObservation

INSULATOR_SPAN_M = 1.2
INSULATOR_HEIGHT_M = 0.15

def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])

def pixel_ray(u: float, v: float, K: np.ndarray) -> np.ndarray:
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    return np.array([(u - cx) / fx, (v - cy) / fy, 1.0])

def estimate_pylon_position(pylon: PylonObservation,
                            K: np.ndarray,
                            cam_xyz: Tuple[float, float, float],
                            cam_R: np.ndarray) -> Optional[Tuple[float, float, float]]:
    if K is None or K.shape != (3, 3):
        return None
    ins = pylon.insulators
    if not ins:
        return None

    fx, fy = float(K[0, 0]), float(K[1, 1])

    left = [i.detection for i in ins if i.detection.cx <= pylon.center_x]
    right = [i.detection for i in ins if i.detection.cx > pylon.center_x]

    Z = None
    if left and right:
        lx = float(np.mean([d.cx for d in left]))
        rx = float(np.mean([d.cx for d in right]))
        span = abs(rx - lx)
        if span > 4.0:
            Z = fx * INSULATOR_SPAN_M / span
    if Z is None:
        h_px = float(np.median([i.detection.bbox[3] for i in ins]))
        if h_px <= 2.0:
            return None
        Z = fy * INSULATOR_HEIGHT_M / h_px

    u = pylon.center_x
    v = float(np.mean([i.detection.cy for i in ins]))

    p_cam = Z * pixel_ray(u, v, K)
    p_map = cam_R.dot(p_cam) + np.asarray(cam_xyz, dtype=float)
    return float(p_map[0]), float(p_map[1]), float(Z)
