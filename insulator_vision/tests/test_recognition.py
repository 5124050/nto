
from __future__ import annotations

import argparse
import os
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from insulator_vision import InsulatorDetector, group_pylons  # noqa: E402
from insulator_vision.io_utils import imread_unicode, imwrite_unicode  # noqa: E402
from tools.make_test_scene import render_pylon_scene  # noqa: E402

def evaluate(img: np.ndarray, gt: dict, detector: InsulatorDetector) -> dict:
    dets = detector.detect(img)
    pylons = group_pylons(dets, img)
    errors = []

    if len(pylons) != 1:
        errors.append("pylons=%d ( 1)" % len(pylons))
        return {"ok": False, "errors": errors, "found": len(dets)}

    pylon = pylons[0]
    if pylon.numbering != gt["numbering"]:
        errors.append("numbering=%s ( %s)" % (pylon.numbering, gt["numbering"]))

    got = {i.number: i for i in pylon.insulators}
    for ref in gt["insulators"]:
        n = ref["number"]
        if n not in got:
            errors.append("#%d " % n)
            continue
        if got[n].color != ref["color"]:
            errors.append("#%d %s ( %s)" % (n, got[n].color, ref["color"]))
        elif got[n].status != ref["status"]:
            errors.append("#%d %s ( %s)" % (n, got[n].status, ref["status"]))
    if len(got) > 4:
        errors.append(" : %d" % len(got))

    return {"ok": not errors, "errors": errors, "found": len(dets)}

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", "--num", type=int, default=30)
    ap.add_argument("--save-bad", action="store_true")
    ap.add_argument("--reference", default=os.path.join(ROOT, "tests", "reference_pylon.png"))
    args = ap.parse_args()

    detector = InsulatorDetector()

    total = 0
    passed = 0
    color_total = 0
    color_ok = 0
    failed = []

    for seed in range(args.num):
        front = (seed % 3) != 0
        img, gt = render_pylon_scene(seed, front=front)
        res = evaluate(img, gt, detector)
        total += 1
        passed += int(res["ok"])
        color_total += 4
        color_ok += 4 - len([e for e in res["errors"] if "" in e or "" in e])
        if not res["ok"]:
            failed.append((seed, res["errors"]))
            if args.save_bad:
                imwrite_unicode(os.path.join(ROOT, "tests", "bad_%03d.png" % seed), img)

    print(" : %d/%d " % (passed, total))
    print(" /: %d/%d" % (color_ok, color_total))
    for seed, errs in failed[:12]:
        print("  seed %3d: %s" % (seed, "; ".join(errs)))

    ref_ok = None
    if os.path.exists(args.reference):
        img = imread_unicode(args.reference)
        dets = detector.detect(img)
        pylons = group_pylons(dets, img)
        expected = {1: "black", 2: "brown", 3: "red", 4: "black"}
        if len(pylons) == 1:
            got = {i.number: i.color for i in pylons[0].insulators}
            ref_ok = (got == expected and pylons[0].numbering == "front")
            print(" : %s -> %s" % (
                "OK" if ref_ok else "FAIL", got))
        else:
            ref_ok = False
            print(" : FAIL, %d" % len(pylons))

    ok = passed >= int(0.95 * total) and (ref_ok is not False)
    print(":", "OK" if ok else " ")
    return 0 if ok else 1

if __name__ == "__main__":
    sys.exit(main())
