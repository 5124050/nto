
from __future__ import annotations

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from insulator_vision.detector import InsulatorDetection  # noqa: E402
from insulator_vision.pylon import NumberedInsulator, PylonObservation  # noqa: E402
from insulator_vision.registry import PylonRegistry  # noqa: E402

def make_pylon(colors, conf=0.8, numbering="front", cx=100.0):
    dets = []
    for i, c in enumerate(colors, start=1):
        d = InsulatorDetection(
            bbox=(int(cx + i * 50), 100, 30, 50), color=c,
            status={"black": "ok", "brown": "wear", "red": "defect"}[c],
            confidence=conf, lab=(20.0, 128.0, 129.0), area=1500, hsv=(0.0, 5.0, 25.0),
        )
        dets.append(NumberedInsulator(number=i, detection=d))
    return PylonObservation(pylon_id="obs", numbering=numbering, insulators=dets,
                            bbox=(100, 100, 300, 50))

def main() -> int:
    failures = 0
    reg = PylonRegistry(merge_distance=0.6)

    reg.update(make_pylon(["black", "brown", "red", "black"], conf=0.6), (1.0, 2.0, 4.0), 1.0)
    reg.update(make_pylon(["black", "brown", "red", "black"], conf=0.9), (1.05, 2.02, 4.0), 2.0)
    reg.update(make_pylon(["black", "brown", "red", "black"], conf=0.7), (0.98, 1.99, 4.0), 3.0)
    snap = reg.snapshot(4.0, "aruco_map")

    if len(snap["pylons"]) != 1:
        print("FAIL: %d, 1" % len(snap["pylons"]))
        failures += 1
    if snap["count"] != 4:
        print("FAIL: %d, 4" % snap["count"])
        failures += 1
    if any(abs(r["confidence"] - 0.9) > 1e-6 for r in snap["insulators"]):
        print("FAIL: ")
        failures += 1
    p = snap["pylons"][0]
    if abs(p["x"] - 1.0) > 0.1 or abs(p["y"] - 2.0) > 0.1:
        print("FAIL: %.2f, %.2f" % (p["x"], p["y"]))
        failures += 1

    reg.update(make_pylon(["red", "red", "red", "red"], conf=0.8), (5.0, 2.0, 4.0), 5.0)
    snap = reg.snapshot(6.0, "aruco_map")
    if len(snap["pylons"]) != 2:
        print("FAIL: %d, 2" % len(snap["pylons"]))
        failures += 1
    if snap["count"] != 8:
        print("FAIL: %d, 8" % snap["count"])
        failures += 1

    reg2 = PylonRegistry()
    reg2.update(make_pylon(["black"] * 4), None, 1.0)
    reg2.update(make_pylon(["black"] * 4), None, 2.0)
    if len(reg2.snapshot(3.0, "map")["pylons"]) != 1:
        print("FAIL: TF ")
        failures += 1

    print(":", "OK" if failures == 0 else " ")
    return 0 if failures == 0 else 1

if __name__ == "__main__":
    sys.exit(main())
