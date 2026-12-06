
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .palette import ColorClassifier, ColorResult

@dataclass
class DetectorConfig:
    sat_min: int = 70
    v_min: int = 30
    dark_v_max: int = 80

    close_ksize: int = 0
    open_ksize: int = 0

    min_area_frac: float = 0.00035
    max_area_frac: float = 0.20
    min_area_px: int = 220
    min_width_px: int = 8
    min_height_px: int = 14
    min_aspect: float = 0.85         # h / w
    max_aspect: float = 6.0
    min_fill: float = 0.30 # / bbox
    min_solidity: float = 0.55

    nms_iou: float = 0.35
    core_erode: int = 2

    black_v_max: float = 95.0
    black_s_max: float = 70.0
    min_sat: float = 85.0
    red_hue_max: float = 9.0
    brown_hue_max: float = 34.0

@dataclass
class InsulatorDetection:
    bbox: Tuple[int, int, int, int]          # x, y, w, h
    color: str
    status: str
    confidence: float
    lab: Tuple[float, float, float]
    area: int
    hsv: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    centroid: Tuple[float, float] = field(init=False)
    color_result: Optional[ColorResult] = None

    def __post_init__(self) -> None:
        x, y, w, h = self.bbox
        self.centroid = (x + w / 2.0, y + h / 2.0)

    @property
    def cx(self) -> float:
        return self.centroid[0]

    @property
    def cy(self) -> float:
        return self.centroid[1]

    @property
    def bottom(self) -> int:
        return self.bbox[1] + self.bbox[3]

    def to_dict(self) -> dict:
        return {
            "bbox": [int(v) for v in self.bbox],
            "centroid": [round(self.cx, 2), round(self.cy, 2)],
            "color": self.color,
            "status": self.status,
            "confidence": round(self.confidence, 4),
            "lab": [round(v, 2) for v in self.lab],
            "hsv": [round(v, 1) for v in self.hsv],
            "area": int(self.area),
        }

def _odd(n: int) -> int:
    n = max(1, int(n))
    return n if n % 2 == 1 else n + 1

class InsulatorDetector:
    def __init__(self, config: Optional[DetectorConfig] = None,
                 classifier: Optional[ColorClassifier] = None) -> None:
        self.cfg = config or DetectorConfig()
        self.classifier = classifier or ColorClassifier(
            black_v_max=self.cfg.black_v_max,
            black_s_max=self.cfg.black_s_max,
            min_sat=self.cfg.min_sat,
            red_hue_max=self.cfg.red_hue_max,
            brown_hue_max=self.cfg.brown_hue_max,
        )

    # ------------------------------------------------------------------
    def build_mask(self, image_bgr: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
        s = hsv[:, :, 1]
        v = hsv[:, :, 2]
        mask = ((s >= self.cfg.sat_min) & (v >= self.cfg.v_min)) | (v <= self.cfg.dark_v_max)
        mask = mask.astype(np.uint8) * 255

        ref = min(image_bgr.shape[:2])
        close_k = self.cfg.close_ksize or _odd(max(3, int(round(ref * 0.0045))))
        open_k = self.cfg.open_ksize or _odd(max(3, int(round(ref * 0.0060))))

        if close_k > 0:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
        if open_k > 0:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
        return mask

    # ------------------------------------------------------------------
    def detect(self, image_bgr: np.ndarray) -> List[InsulatorDetection]:
        if image_bgr is None or image_bgr.size == 0:
            return []
        if image_bgr.ndim == 2:
            image_bgr = cv2.cvtColor(image_bgr, cv2.COLOR_GRAY2BGR)

        cfg = self.cfg
        H, W = image_bgr.shape[:2]
        frame_area = float(H * W)
        min_area = max(cfg.min_area_px, int(cfg.min_area_frac * frame_area))
        max_area = int(cfg.max_area_frac * frame_area)

        mask = self.build_mask(image_bgr)
        lab_img = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2LAB)
        hsv_img = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)

        num, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        dets: List[InsulatorDetection] = []

        for i in range(1, num):
            x, y, w, h, area = (int(stats[i, cv2.CC_STAT_LEFT]),
                                int(stats[i, cv2.CC_STAT_TOP]),
                                int(stats[i, cv2.CC_STAT_WIDTH]),
                                int(stats[i, cv2.CC_STAT_HEIGHT]),
                                int(stats[i, cv2.CC_STAT_AREA]))
            if area < min_area or area > max_area:
                continue
            if w < cfg.min_width_px or h < cfg.min_height_px:
                continue
            aspect = h / float(w)
            if aspect < cfg.min_aspect or aspect > cfg.max_aspect:
                continue
            fill = area / float(w * h)
            if fill < cfg.min_fill:
                continue

            comp = (labels[y:y + h, x:x + w] == i).astype(np.uint8)
            cnts, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not cnts:
                continue
            cnt = max(cnts, key=cv2.contourArea)
            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            if hull_area <= 0:
                continue
            solidity = area / hull_area
            if solidity < cfg.min_solidity:
                continue

            if cfg.core_erode > 0 and min(w, h) > 2 * cfg.core_erode + 2:
                k = np.ones((cfg.core_erode, cfg.core_erode), np.uint8)
                core = cv2.erode(comp, k, iterations=1)
            else:
                core = comp
            if core.sum() < 20:
                core = comp
            pixels = lab_img[y:y + h, x:x + w][core.astype(bool)]
            if pixels.size == 0:
                continue
            lab = tuple(float(v) for v in np.median(pixels, axis=0))
            px_hsv = hsv_img[y:y + h, x:x + w][core.astype(bool)]
            hsv = tuple(float(v) for v in np.median(px_hsv, axis=0))

            res = self.classifier.classify_hsv(hsv, lab)  # type: ignore[arg-type]
            if res.color is None:
                continue

            dets.append(InsulatorDetection(
                bbox=(x, y, w, h),
                color=res.color,
                status=res.status or "",
                confidence=res.confidence,
                lab=lab,  # type: ignore[arg-type]
                area=area,
                hsv=hsv,  # type: ignore[arg-type]
                color_result=res,
            ))

        dets = self._nms(dets, cfg.nms_iou)
        dets.sort(key=lambda d: (round(d.cy / 40.0), d.cx))
        return dets

    # ------------------------------------------------------------------
    @staticmethod
    def _iou(a: Tuple[int, int, int, int], b: Tuple[int, int, int, int]) -> float:
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        x1, y1 = max(ax, bx), max(ay, by)
        x2, y2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
        if x2 <= x1 or y2 <= y1:
            return 0.0
        inter = (x2 - x1) * (y2 - y1)
        return inter / float(aw * ah + bw * bh - inter)

    def _nms(self, dets: Sequence[InsulatorDetection], iou_thr: float) -> List[InsulatorDetection]:
        order = sorted(dets, key=lambda d: d.confidence * d.area, reverse=True)
        kept: List[InsulatorDetection] = []
        for d in order:
            if all(self._iou(d.bbox, k.bbox) < iou_thr for k in kept):
                kept.append(d)
        return kept

def detect_insulators(image_bgr: np.ndarray,
                      config: Optional[DetectorConfig] = None) -> List[InsulatorDetection]:
    return InsulatorDetector(config).detect(image_bgr)
