
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
DEFAULT_PROTOTYPES: Dict[str, Tuple[float, float, float]] = {
    "black": (17.0, 128.0, 129.0),
    "brown": (44.0, 140.0, 143.0),
    "red": (69.0, 168.0, 160.0),
}

REJECT_PROTOTYPES: Dict[str, Tuple[float, float, float]] = {
    "blue_plate": (73.0, 198.0, 32.0),
    "grey_metal": (235.0, 130.0, 128.0),
}

STATUS_BY_COLOR: Dict[str, str] = {
    "black": "ok",
    "brown": "wear",
    "red": "defect",
}

COLOR_BGR: Dict[str, Tuple[int, int, int]] = {
    "black": (30, 30, 30),
    "brown": (40, 90, 140),
    "red": (40, 40, 220),
    "unknown": (200, 200, 200),
}

@dataclass
class ColorResult:
    color: Optional[str]
    status: Optional[str]
    confidence: float
    distance: float
    runner_up: Optional[str] = None
    margin: float = 0.0

class ColorClassifier:

    def __init__(
        self,
        prototypes: Optional[Dict[str, Tuple[float, float, float]]] = None,
        reject_prototypes: Optional[Dict[str, Tuple[float, float, float]]] = None,
        black_v_max: float = 95.0,
        black_s_max: float = 70.0,
        dark_black_v_max: float = 62.0,
        dark_black_s_max: float = 125.0,
        min_sat: float = 85.0,
        min_v: float = 25.0,
        red_hue_max: float = 9.0,
        red_hue_min: float = 168.0,
        brown_hue_min: float = 9.0,
        brown_hue_max: float = 34.0,
    ) -> None:
        self.prototypes = dict(prototypes or DEFAULT_PROTOTYPES)
        self.reject_prototypes = dict(reject_prototypes or REJECT_PROTOTYPES)
        self.black_v_max = float(black_v_max)
        self.black_s_max = float(black_s_max)
        self.dark_black_v_max = float(dark_black_v_max)
        self.dark_black_s_max = float(dark_black_s_max)
        self.min_sat = float(min_sat)
        self.min_v = float(min_v)
        self.red_hue_max = float(red_hue_max)
        self.red_hue_min = float(red_hue_min)
        self.brown_hue_min = float(brown_hue_min)
        self.brown_hue_max = float(brown_hue_max)

    def _vec(self, lab: Tuple[float, float, float], l_weight: float = 0.6) -> np.ndarray:
        l, a, b = lab
        return np.array([l * l_weight, a - 128.0, b - 128.0], dtype=np.float64)

    def lab_distance(self, lab: Tuple[float, float, float], proto: Tuple[float, float, float]) -> float:
        return float(np.linalg.norm(self._vec(lab) - self._vec(proto)))

    def classify_hsv(self,
                     hsv: Tuple[float, float, float],
                     lab: Optional[Tuple[float, float, float]] = None) -> ColorResult:
        h, s, v = float(hsv[0]), float(hsv[1]), float(hsv[2])

        if (v <= self.black_v_max and s <= self.black_s_max) or \
           (v <= self.dark_black_v_max and s <= self.dark_black_s_max):
            conf = _clip((self.black_v_max - v) / max(1.0, self.black_v_max - 20.0))
            conf = 0.55 + 0.45 * conf
            return ColorResult("black", "ok", float(conf), 0.0)

        if s < self.min_sat or v < self.min_v:
            return ColorResult(None, None, 0.0, 0.0)

        if h <= self.red_hue_max or h >= self.red_hue_min:
            d = min(abs(h - 0.0), abs(h - 180.0))
            conf = 0.55 + 0.45 * _clip((self.red_hue_max - d) / self.red_hue_max)
            return ColorResult("red", "defect", float(conf), float(d), runner_up="brown")

        if self.brown_hue_min <= h <= self.brown_hue_max:
            mid = 0.5 * (self.brown_hue_min + self.brown_hue_max)
            half = 0.5 * (self.brown_hue_max - self.brown_hue_min)
            conf = 0.55 + 0.45 * _clip(1.0 - abs(h - mid) / half)
            return ColorResult("brown", "wear", float(conf), float(abs(h - mid)), runner_up="red")

        return ColorResult(None, None, 0.0, 0.0)

    def classify_lab(self, lab: Tuple[float, float, float]) -> ColorResult:
        l, a, b = (float(v) for v in lab)
        chroma = float(np.hypot(a - 128.0, b - 128.0))
        if chroma < 12.0 and l > 90.0:
            return ColorResult(None, None, 0.0, 1e9)
        scored = sorted(((self.lab_distance(lab, p), n) for n, p in self.prototypes.items()),
                        key=lambda t: t[0])
        d1, n1 = scored[0]
        d2, n2 = scored[1]
        if n1 == "black" and l > 70.0:
            return ColorResult(None, None, 0.0, d1, runner_up=n2, margin=d2 - d1)
        if d1 > 46.0:
            return ColorResult(None, None, 0.0, d1, runner_up=n2, margin=d2 - d1)
        conf = 0.5 * max(0.0, 1.0 - d1 / 46.0) + 0.5 * min(1.0, max(0.0, (d2 - d1) / 20.0))
        return ColorResult(n1, STATUS_BY_COLOR[n1], float(conf), d1, runner_up=n2, margin=d2 - d1)

def _clip(x: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, x))

def lab_from_bgr(bgr: Tuple[int, int, int]) -> Tuple[float, float, float]:
    """BGR (0..255) -> Lab (OpenCV 8-bit)."""
    import cv2

    px = np.uint8([[[int(bgr[0]), int(bgr[1]), int(bgr[2])]]])
    lab = cv2.cvtColor(px, cv2.COLOR_BGR2LAB)[0, 0]
    return float(lab[0]), float(lab[1]), float(lab[2])

def hsv_from_bgr(bgr: Tuple[int, int, int]) -> Tuple[float, float, float]:
    """BGR (0..255) -> HSV (OpenCV 8-bit: H 0..179)."""
    import cv2

    px = np.uint8([[[int(bgr[0]), int(bgr[1]), int(bgr[2])]]])
    hsv = cv2.cvtColor(px, cv2.COLOR_BGR2HSV)[0, 0]
    return float(hsv[0]), float(hsv[1]), float(hsv[2])
