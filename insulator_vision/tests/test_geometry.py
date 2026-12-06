
from __future__ import annotations

import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from insulator_vision.detector import InsulatorDetection  # noqa: E402
from insulator_vision.geometry import estimate_pylon_position  # noqa: E402
from insulator_vision.pylon import NumberedInsulator, PylonObservation  # noqa: E402

CAM_R = np.array([[0.0, 0.0, 1.0],
                  [-1.0, 0.0, 0.0],
                  [0.0, -1.0, 0.0]])
K = np.array([[600.0, 0.0, 320.0],
              [0.0, 600.0, 240.0],
              [0.0, 0.0, 1.0]])

def project(p_map: np.ndarray, cam_pos: np.ndarray) -> tuple:
    p_cam = CAM_R.T.dot(p_map - cam_pos)
    u = K[0, 0] * p_cam[0] / p_cam[2] + K[0, 2]
    v = K[1, 1] * p_cam[1] / p_cam[2] + K[1, 2]
    return u, v, p_cam[2]

def make_pylon(cam_pos, pylon_xy, yaw=0.0) -> PylonObservation:
    boxes = []
    for dx, dz in ((0.6, 1.2), (-0.6, 1.2), (-0.6, 0.9), (0.6, 0.9)):
        p = np.array([pylon_xy[0] - dx * np.sin(yaw),
                      pylon_xy[1] + dx * np.cos(yaw),
                      dz])
        u, v, z = project(p, cam_pos)
        w = K[0, 0] * 0.10 / z
        h = K[1, 1] * 0.15 / z
        boxes.append((u, v, w, h))

    dets = []
    for i, (u, v, w, h) in enumerate(boxes, start=1):
        d = InsulatorDetection(
            bbox=(int(round(u - w / 2)), int(round(v - h / 2)), int(round(w)), int(round(h))),
            color="black", status="ok", confidence=0.9,
            lab=(20.0, 128.0, 129.0), area=int(w * h), hsv=(0.0, 5.0, 25.0),
        )
        dets.append(NumberedInsulator(number=i, detection=d))

    xs = [b[0] - b[2] / 2 for b in boxes]
    xe = [b[0] + b[2] / 2 for b in boxes]
    ys = [b[1] - b[3] / 2 for b in boxes]
    ye = [b[1] + b[3] / 2 for b in boxes]
    bbox = (int(min(xs)), int(min(ys)), int(max(xe) - min(xs)), int(max(ye) - min(ys)))
    return PylonObservation(pylon_id="p", numbering="front", insulators=dets, bbox=bbox)

def main() -> int:
    failures = 0
    cases = [
        (np.array([0.0, 0.0, 1.5]), (4.0, 0.0)),
        (np.array([0.0, 0.0, 1.5]), (2.5, 0.0)),
        (np.array([0.0, 0.0, 2.0]), (6.0, 0.0)),
        (np.array([0.0, 0.0, 1.2]), (3.0, 0.0)),
    ]
    for i, (cam_pos, pylon_xy) in enumerate(cases):
        pylon = make_pylon(cam_pos, pylon_xy)
        est = estimate_pylon_position(pylon, K, tuple(cam_pos), CAM_R)
        if est is None:
            print(" %d: " % i)
            failures += 1
            continue
        err = float(np.hypot(est[0] - pylon_xy[0], est[1] - pylon_xy[1]))
        print(" %d: (%.2f, %.2f) (%.2f, %.2f) %.3f " %
              (i, pylon_xy[0], pylon_xy[1], est[0], est[1], err))
        if err > 0.15:
            failures += 1

    print(":", "OK" if failures == 0 else " ")
    return 0 if failures == 0 else 1

if __name__ == "__main__":
    sys.exit(main())
