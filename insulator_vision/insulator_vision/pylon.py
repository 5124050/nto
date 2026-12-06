
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .detector import InsulatorDetection

@dataclass
class PlateDetection:
    bbox: Tuple[int, int, int, int]
    area: int
    centroid: Tuple[float, float] = field(init=False)

    def __post_init__(self) -> None:
        x, y, w, h = self.bbox
        self.centroid = (x + w / 2.0, y + h / 2.0)

@dataclass
class NumberedInsulator:
    number: int
    detection: InsulatorDetection

    @property
    def color(self) -> str:
        return self.detection.color

    @property
    def status(self) -> str:
        return self.detection.status

    def to_dict(self) -> dict:
        d = self.detection.to_dict()
        d.update({
            "number": self.number,
        })
        return d

@dataclass
class PylonObservation:
    pylon_id: str
    numbering: str                     # "front" | "back" | "unknown"
    insulators: List[NumberedInsulator]
    bbox: Tuple[int, int, int, int]
    plate: Optional[PlateDetection] = None

    @property
    def center_x(self) -> float:
        return self.bbox[0] + self.bbox[2] / 2.0

    def to_dict(self) -> dict:
        return {
            "pylon_id": self.pylon_id,
            "numbering": self.numbering,
            "bbox": [int(v) for v in self.bbox],
            "insulators": [i.to_dict() for i in self.insulators],
        }

# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
def detect_blue_plate(image_bgr: np.ndarray,
                      min_area_frac: float = 0.0004,
                      max_area_frac: float = 0.06) -> Optional[PlateDetection]:
    if image_bgr is None or image_bgr.size == 0:
        return None
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    mask = ((h >= 100) & (h <= 135) & (s >= 140) & (v >= 45)).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)

    H, W = image_bgr.shape[:2]
    frame = float(H * W)
    num, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)

    best: Optional[PlateDetection] = None
    best_score = 0.0
    for i in range(1, num):
        x, y, w, hh, area = (int(stats[i, cv2.CC_STAT_LEFT]), int(stats[i, cv2.CC_STAT_TOP]),
                             int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT]),
                             int(stats[i, cv2.CC_STAT_AREA]))
        if area < max(60, min_area_frac * frame) or area > max_area_frac * frame:
            continue
        if w < 6 or hh < 6:
            continue
        aspect = w / float(hh)
        if not (0.45 <= aspect <= 2.2):
            continue
        fill = area / float(w * hh)
        if fill < 0.55:
            continue
        score = area * fill
        if score > best_score:
            best_score = score
            best = PlateDetection(bbox=(x, y, w, hh), area=area)
    return best

# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
def _cluster_by_x(dets: Sequence[InsulatorDetection],
                  gap_factor: float = 16.0) -> List[List[InsulatorDetection]]:
    if not dets:
        return []
    ordered = sorted(dets, key=lambda d: d.cx)

    clusters: List[List[InsulatorDetection]] = [[ordered[0]]]
    for d in ordered[1:]:
        prev = clusters[-1][-1]
        gap = d.cx - prev.cx
        limit = gap_factor * min(prev.bbox[2], d.bbox[2])
        if gap > limit:
            clusters.append([d])
        else:
            clusters[-1].append(d)

    result: List[List[InsulatorDetection]] = []
    for c in clusters:
        while len(c) > 4:
            gaps = [(c[i + 1].cx - c[i].cx, i) for i in range(len(c) - 1)]
            _, idx = max(gaps)
            result.append(c[:idx + 1])
            c = c[idx + 1:]
        result.append(c)
    return result

def _split_rows(dets: Sequence[InsulatorDetection]) -> Tuple[List[InsulatorDetection],
                                                            List[InsulatorDetection]]:
    if len(dets) < 2:
        return list(dets), []
    ordered = sorted(dets, key=lambda d: d.cy)
    if len(ordered) >= 4:
        gaps = [(ordered[i + 1].cy - ordered[i].cy, i) for i in range(len(ordered) - 1)]
        gaps_sorted = sorted(gaps, reverse=True)
        g0, idx = gaps_sorted[0]
        heights = sorted(d.bbox[3] for d in ordered)
        med_h = heights[len(heights) // 2]
        if g0 > 0.45 * med_h:
            return ordered[:idx + 1], ordered[idx + 1:]
    mid = (ordered[0].cy + ordered[-1].cy) / 2.0
    top = [d for d in ordered if d.cy < mid]
    bottom = [d for d in ordered if d.cy >= mid]
    if not top or not bottom:
        return list(dets), []
    return top, bottom

def _pick_side(row: Sequence[InsulatorDetection], side: str,
               cx0: float) -> Optional[InsulatorDetection]:
    if not row:
        return None
    if side == "left":
        cands = [d for d in row if d.cx < cx0]
        if not cands:
            cands = [min(row, key=lambda d: d.cx)]
        return max(cands, key=lambda d: d.confidence)
    cands = [d for d in row if d.cx >= cx0]
    if not cands:
        cands = [max(row, key=lambda d: d.cx)]
    return max(cands, key=lambda d: d.confidence)

def number_insulators(dets: Sequence[InsulatorDetection],
                      has_plate: bool,
                      pylon_cx: Optional[float] = None) -> List[NumberedInsulator]:
    dets = list(dets)
    if not dets:
        return []
    if pylon_cx is None:
        pylon_cx = float(np.mean([d.cx for d in dets]))

    top, bottom = _split_rows(dets)

    if has_plate:
        plan = {
            1: (top, "right"),
            2: (top, "left"),
            3: (bottom, "left"),
            4: (bottom, "right"),
        }
    else:
        plan = {
            1: (top, "left"),
            2: (top, "right"),
            3: (bottom, "right"),
            4: (bottom, "left"),
        }

    used: set = set()
    out: List[NumberedInsulator] = []
    for number in (1, 2, 3, 4):
        row, side = plan[number]
        pick = _pick_side(row, side, pylon_cx)
        if pick is None:
            continue
        if id(pick) in used:
            continue
        used.add(id(pick))
        out.append(NumberedInsulator(number=number, detection=pick))
    return out

def group_pylons(dets: Sequence[InsulatorDetection],
                 image_bgr: np.ndarray,
                 pylon_prefix: str = "pylon",
                 gap_factor: float = 16.0) -> List[PylonObservation]:
    plate = detect_blue_plate(image_bgr)
    clusters = _cluster_by_x(dets, gap_factor=gap_factor)
    clusters.sort(key=lambda c: min(d.cx for d in c))

    pylons: List[PylonObservation] = []
    for idx, cluster in enumerate(clusters):
        xs = [d.bbox[0] for d in cluster]
        ys = [d.bbox[1] for d in cluster]
        xe = [d.bbox[0] + d.bbox[2] for d in cluster]
        ye = [d.bbox[1] + d.bbox[3] for d in cluster]
        bbox = (min(xs), min(ys), max(xe) - min(xs), max(ye) - min(ys))

        cluster_plate = None
        numbering = "unknown"
        if plate is not None:
            px, py = plate.centroid
            if bbox[0] - bbox[2] * 0.3 <= px <= bbox[0] + bbox[2] * 1.3:
                cluster_plate = plate
                numbering = "front"
        if numbering == "unknown":
            numbering = "back"

        numbered = number_insulators(cluster, has_plate=(numbering == "front"))
        pylons.append(PylonObservation(
            pylon_id="%s_%d" % (pylon_prefix, idx + 1),
            numbering=numbering,
            insulators=numbered,
            bbox=bbox,
            plate=cluster_plate,
        ))
    return pylons
