
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .pylon import PylonObservation

class PylonRegistry:
    def __init__(self, merge_distance: float = 0.6, ema_alpha: float = 0.5,
                 stale_after: float = 3.0) -> None:
        self.merge_distance = float(merge_distance)
        self.ema_alpha = float(ema_alpha)
        self.stale_after = float(stale_after)
        self._items: List[Dict] = []
        self._next_id = 1

    @property
    def items(self) -> List[Dict]:
        return self._items

    # ------------------------------------------------------------------
    def _match(self, x: Optional[float], y: Optional[float]) -> Optional[Dict]:
        if x is None or y is None:
            return None
        best = None
        best_d = self.merge_distance
        for item in self._items:
            if item["x"] is None or item["y"] is None:
                continue
            d = math.hypot(item["x"] - x, item["y"] - y)
            if d < best_d:
                best, best_d = item, d
        return best

    def _match_recent(self, stamp: float) -> Optional[Dict]:
        recent = [i for i in self._items
                  if i.get("last_stamp") is not None
                  and stamp - i["last_stamp"] <= self.stale_after]
        if not recent:
            return None
        return max(recent, key=lambda i: i["last_stamp"])

    def update(self, pylon: PylonObservation,
               position: Optional[Tuple[float, float, float]],
               stamp: float) -> Dict:
        x, y = (position[0], position[1]) if position else (None, None)
        item = self._match(x, y)
        if item is None and x is None:
            item = self._match_recent(stamp)
        if item is None:
            item = {
                "pylon_id": "pylon_%d" % self._next_id,
                "x": x, "y": y,
                "numbering": pylon.numbering,
                "insulators": {},
            }
            self._next_id += 1
            self._items.append(item)
        else:
            a = self.ema_alpha
            if x is not None:
                item["x"] = x if item["x"] is None else (1 - a) * item["x"] + a * x
                item["y"] = y if item["y"] is None else (1 - a) * item["y"] + a * y
            if pylon.numbering == "front":
                item["numbering"] = "front"

        for ins in pylon.insulators:
            rec = item["insulators"].get(ins.number)
            if rec is None or ins.detection.confidence > rec["confidence"]:
                item["insulators"][ins.number] = {
                    "number": ins.number,
                    "color": ins.color,
                    "status": ins.status,
                    "confidence": float(ins.detection.confidence),
                    "stamp": float(stamp),
                }
        item["last_stamp"] = float(stamp)
        return item

    # ------------------------------------------------------------------
    def snapshot(self, stamp: float, frame_id: str) -> Dict:
        records = []
        pylons = []
        for item in self._items:
            pylons.append({
                "pylon_id": item["pylon_id"],
                "x": item["x"], "y": item["y"],
                "numbering": item["numbering"],
                "insulators": [item["insulators"][n] for n in sorted(item["insulators"])],
            })
            for n in sorted(item["insulators"]):
                r = item["insulators"][n]
                records.append({
                    "pylon_id": item["pylon_id"],
                    "x": item["x"], "y": item["y"],
                    "number": n,
                    "color": r["color"],
                    "status": r["status"],
                    "confidence": round(r["confidence"], 3),
                })
        return {
            "stamp": round(float(stamp), 3),
            "frame_id": frame_id,
            "count": len(records),
            "insulators": records,
            "pylons": pylons,
        }
