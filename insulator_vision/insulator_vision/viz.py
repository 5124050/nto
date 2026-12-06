
from __future__ import annotations

from typing import Iterable, Optional, Sequence

import cv2
import numpy as np

from .palette import COLOR_BGR
from .pylon import PlateDetection, PylonObservation

def draw_detections(image_bgr: np.ndarray,
                    pylons: Sequence[PylonObservation],
                    plate: Optional[PlateDetection] = None,
                    show_mask: bool = False) -> np.ndarray:
    out = image_bgr.copy()
    thickness = max(2, int(round(min(out.shape[:2]) / 400.0)))

    for pylon in pylons:
        x, y, w, h = pylon.bbox
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 200, 255), thickness)
        cv2.putText(out, "%s [%s]" % (pylon.pylon_id, pylon.numbering),
                    (x, max(12, y - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5 * thickness, (0, 160, 220), thickness)

        for ins in pylon.insulators:
            d = ins.detection
            bx, by, bw, bh = d.bbox
            col = COLOR_BGR.get(d.color, (200, 200, 200))
            cv2.rectangle(out, (bx, by), (bx + bw, by + bh), col, thickness)
            label = "#%d %s/%s %.2f" % (ins.number, d.color, d.status, d.confidence)
            ty = max(11, by - 4)
            cv2.putText(out, label, (bx, ty), cv2.FONT_HERSHEY_SIMPLEX,
                        0.42 * thickness, col, max(1, thickness - 1))

    if plate is not None:
        x, y, w, h = plate.bbox
        cv2.rectangle(out, (x, y), (x + w, y + h), (255, 0, 0), thickness)

    return out

def draw_mask(mask: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
