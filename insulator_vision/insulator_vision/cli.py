
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from typing import Any, Dict, List

import cv2

from .detector import DetectorConfig, InsulatorDetector
from .io_utils import imread_unicode, imwrite_unicode
from .pylon import group_pylons
from .viz import draw_detections

IMAGE_EXT = (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp")

_gui_ok = True

def _show(title: str, image) -> bool:
    global _gui_ok
    if not _gui_ok:
        return False
    try:
        cv2.imshow(title, image)
        return True
    except cv2.error:
        _gui_ok = False
        return False

def _wait(ms: int) -> int:
    try:
        return cv2.waitKey(ms) & 0xFF
    except cv2.error:
        return 255

def _close_windows() -> None:
    try:
        cv2.destroyAllWindows()
    except cv2.error:
        pass

def process_image(path: str, detector: InsulatorDetector, pylon_prefix: str = "pylon") -> Dict[str, Any]:
    img = imread_unicode(path)
    if img is None:
        raise SystemExit(" : %s" % path)
    dets = detector.detect(img)
    pylons = group_pylons(dets, img, pylon_prefix=pylon_prefix)
    return {"image": path, "pylons": [p.to_dict() for p in pylons]}

def _print_report(result: Dict[str, Any]) -> None:
    print(result["image"])
    for p in result["pylons"]:
        print("  %s (%s)" % (p["pylon_id"], p["numbering"]))
        for ins in p["insulators"]:
            print("    #%d  %-6s %-7s conf=%.2f  bbox=%s" % (
                ins["number"], ins["color"], ins["status"], ins["confidence"], ins["bbox"]))
    if not result["pylons"]:
        print(" ")

def main(argv: List[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=" ")
    ap.add_argument("input", help=", ")
    ap.add_argument("--out", help=" /")
    ap.add_argument("--json", help=" JSON ")
    ap.add_argument("--pylon-prefix", default="pylon")
    ap.add_argument("--no-display", action="store_true", help=" ")
    ap.add_argument("--min-area", type=float, default=None,
                    help=" ( )")
    args = ap.parse_args(argv)

    cfg = DetectorConfig()
    if args.min_area is not None:
        cfg.min_area_frac = args.min_area
    detector = InsulatorDetector(cfg)

    ext = os.path.splitext(args.input)[1].lower()
    is_video = ext in (".mp4", ".avi", ".mov", ".mkv", ".webm")

    if os.path.isdir(args.input):
        paths = sorted(sum((glob.glob(os.path.join(args.input, "*" + e)) for e in IMAGE_EXT), []))
        if not paths:
            raise SystemExit(" : %s" % args.input)
        results = []
        for i, p in enumerate(paths):
            res = process_image(p, detector, "%s_%d" % (args.pylon_prefix, i + 1))
            _print_report(res)
            results.append(res)
            if args.out:
                img = imread_unicode(p)
                dets = detector.detect(img)
                pylons = group_pylons(dets, img, pylon_prefix="%s_%d" % (args.pylon_prefix, i + 1))
                imwrite_unicode(os.path.join(args.out, os.path.basename(p)) if os.path.isdir(args.out) else args.out,
                            draw_detections(img, pylons))
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(results, f, ensure_ascii=False, indent=1)
        return 0

    if is_video:
        cap = cv2.VideoCapture(args.input)
        if not cap.isOpened():
            raise SystemExit(" : %s" % args.input)
        fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        writer = None
        if args.out:
            writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        frames_out = []
        idx = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            dets = detector.detect(frame)
            pylons = group_pylons(dets, frame, pylon_prefix=args.pylon_prefix)
            annotated = draw_detections(frame, pylons)
            if writer is not None:
                writer.write(annotated)
            if not args.no_display and _show("insulators", annotated):
                if _wait(1) == 27:
                    break
            frames_out.append({"frame": idx, "pylons": [p.to_dict() for p in pylons]})
            idx += 1
        cap.release()
        if writer is not None:
            writer.release()
        _close_windows()
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(frames_out, f, ensure_ascii=False, indent=1)
        return 0

    res = process_image(args.input, detector, args.pylon_prefix)
    _print_report(res)
    img = imread_unicode(args.input)
    dets = detector.detect(img)
    pylons = group_pylons(dets, img, pylon_prefix=args.pylon_prefix)
    annotated = draw_detections(img, pylons)
    if args.out:
        imwrite_unicode(args.out, annotated)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(res, f, ensure_ascii=False, indent=1)
    if not args.no_display and _show("insulators", annotated):
        _wait(0)
        _close_windows()
    return 0

if __name__ == "__main__":
    sys.exit(main())
