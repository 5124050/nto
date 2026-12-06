
from __future__ import annotations

import json
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from insulator_vision import InsulatorDetector, group_pylons  # noqa: E402
from insulator_vision.io_utils import imread_unicode, imwrite_unicode  # noqa: E402
from insulator_vision.viz import draw_detections  # noqa: E402
from tools.make_test_scene import render_pylon_scene  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "demo_out")

def report(title: str, image, detector) -> None:
    dets = detector.detect(image)
    pylons = group_pylons(dets, image)
    print("\n== %s ==" % title)
    print(" : %d, : %d" % (len(dets), len(pylons)))
    for p in pylons:
        print("  %s (%s), x=%.2f..%.2f" % (p.pylon_id, p.numbering, p.bbox[0], p.bbox[0] + p.bbox[2]))
        for i in p.insulators:
            print("    #%d  %-5s %-7s conf=%.2f" % (
                i.number, i.color, i.status, i.detection.confidence))
    name = title.replace(" ", "_").replace(":", "") + ".png"
    imwrite_unicode(os.path.join(OUT, name), draw_detections(image, pylons))

def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    detector = InsulatorDetector()

    ref = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests", "reference_pylon.png")
    if os.path.exists(ref):
        img = imread_unicode(ref)
        if img is not None:
            report("reference front", img, detector)

    for seed, front in ((1, True), (3, False)):
        img, gt = render_pylon_scene(seed, front=front)
        report("synthetic %s seed %d" % ("front" if front else "back", seed), img, detector)
        print(" :", json.dumps(gt, ensure_ascii=False))

    print("\n : %s" % OUT)
    return 0

if __name__ == "__main__":
    sys.exit(main())
