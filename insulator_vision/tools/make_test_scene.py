
from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

BGR = {
    "black": (26, 26, 26),
    "brown": (38, 86, 138),
    "red": (38, 38, 208),
}
STATUS = {"black": "ok", "brown": "wear", "red": "defect"}

def _shade(color: Tuple[int, int, int], k: float) -> Tuple[int, int, int]:
    return tuple(int(max(0, min(255, c * k))) for c in color)

def draw_insulator(img: np.ndarray, cx: int, top: int, w: int, h: int,
                   color: str, rng: np.random.Generator) -> None:
    base = BGR[color]
    metal = (150, 152, 155)

    cv2.line(img, (cx, top - int(0.16 * h)), (cx, top), metal, max(2, int(0.05 * w)))
    cv2.ellipse(img, (cx, top - int(0.14 * h)), (int(0.11 * w), int(0.07 * h)),
                0, 0, 360, metal, -1)
    cv2.rectangle(img, (cx - int(0.14 * w), top), (cx + int(0.14 * w), top + int(0.10 * h)),
                  metal, -1)

    body_top = top + int(0.08 * h)
    body_h = int(0.80 * h)
    cv2.rectangle(img, (cx - int(0.17 * w), body_top),
                  (cx + int(0.17 * w), body_top + body_h), _shade(base, 0.75), -1)

    skirts = 5
    for i in range(skirts):
        t = i / float(skirts - 1)
        cy = body_top + int(body_h * (0.12 + 0.72 * t))
        rx = int(0.5 * w * (1.0 - 0.10 * i))
        ry = int(0.075 * h)
        k = 0.95 + 0.10 * rng.random() - 0.05 * t
        cv2.ellipse(img, (cx, cy), (rx, ry), 0, 0, 360, _shade(base, k), -1)
        cv2.ellipse(img, (cx - int(0.25 * rx), cy - int(0.3 * ry)),
                    (int(0.22 * rx), int(0.20 * ry)), 0, 0, 360,
                    _shade(base, k + 0.25), -1)

    cv2.rectangle(img, (cx - int(0.14 * w), body_top + body_h - int(0.05 * h)),
                  (cx + int(0.14 * w), body_top + body_h + int(0.07 * h)), metal, -1)
    cv2.line(img, (cx - int(0.30 * w), body_top + body_h + int(0.07 * h)),
             (cx + int(0.30 * w), body_top + body_h + int(0.07 * h)),
             metal, max(2, int(0.035 * w)))

def render_pylon_scene(seed: int = 0,
                       front: bool = True,
                       colors: Optional[List[str]] = None,
                       size: Tuple[int, int] = (960, 720),
                       tower_h: float = 0.80) -> Tuple[np.ndarray, Dict]:
    rng = np.random.default_rng(seed)
    W, H = size
    img = np.full((H, W, 3), 232, np.uint8)

    grad = np.linspace(-14, 14, H)[:, None, None]
    img = np.clip(img.astype(np.int16) + grad, 0, 255).astype(np.uint8)

    if colors is None:
        colors = ["black", "brown", "red", "black"]
        rng.shuffle(colors)

    h = int(tower_h * H * (0.9 + 0.2 * rng.random()))
    ground = int(H * (0.94 + 0.02 * rng.random()))
    axis_x = int(W * (0.45 + 0.1 * rng.random()))

    half_base = 0.30 / 1.5 * h
    half_top = 0.10 / 1.5 * h
    y_top = ground - h
    metal = (168, 170, 172)
    thick = max(2, int(h * 0.006))

    def tower_half_width(y: float) -> float:
        t = (ground - y) / float(h)
        return half_base + (half_top - half_base) * t

    for sgn in (-1, 1):
        cv2.line(img, (int(axis_x + sgn * half_base), ground),
                 (int(axis_x + sgn * half_top), y_top), metal, thick)

    n_sec = 7
    for i in range(n_sec + 1):
        y = int(y_top + (ground - y_top) * i / n_sec)
        hw = tower_half_width(y)
        cv2.line(img, (int(axis_x - hw), y), (int(axis_x + hw), y), metal, thick)
    for i in range(n_sec):
        y1 = int(y_top + (ground - y_top) * i / n_sec)
        y2 = int(y_top + (ground - y_top) * (i + 1) / n_sec)
        hw1, hw2 = tower_half_width(y1), tower_half_width(y2)
        cv2.line(img, (int(axis_x - hw1), y1), (int(axis_x + hw2), y2), metal, thick)
        cv2.line(img, (int(axis_x + hw1), y1), (int(axis_x - hw2), y2), metal, thick)

    levels = [1.2, 0.9]
    arm = 0.6 / 1.5 * h
    for lv in levels:
        y = int(ground - lv / 1.5 * h)
        hw = tower_half_width(y)
        for sgn in (-1, 1):
            x_out = int(axis_x + sgn * arm)
            x_in = int(axis_x + sgn * hw)
            cv2.line(img, (x_in, y), (x_out, y), metal, thick)
            cv2.line(img, (x_in, y + int(0.06 * h)), (x_out, y), metal, max(2, thick - 1))
            cv2.line(img, (x_in, y), (x_out, y + int(0.06 * h)), metal, max(2, thick - 1))
            cv2.line(img, (x_in, y + int(0.06 * h)), (x_out, y + int(0.06 * h)), metal,
                     max(2, thick - 1))

    plate_size = 0.2 / 1.5 * h
    if front:
        px = int(axis_x - plate_size / 2)
        py = int(ground - 0.6 / 1.5 * h - plate_size / 2)
        cv2.rectangle(img, (px, py), (px + int(plate_size), py + int(plate_size)),
                      (210, 25, 10), -1)
        cv2.rectangle(img, (px, py), (px + int(plate_size), py + int(plate_size)),
                      (150, 15, 5), max(1, thick // 2))

    ins_w = int(0.1 / 1.5 * h)
    ins_h = int(0.15 / 1.5 * h)
    pos = {1: (+1, 1.2), 2: (-1, 1.2), 3: (-1, 0.9), 4: (+1, 0.9)}
    gt_ins = []
    for number in (1, 2, 3, 4):
        sgn, lv = pos[number]
        x = int(axis_x + sgn * arm)
        y = int(ground - lv / 1.5 * h)
        color = colors[number - 1]
        draw_insulator(img, x, y, ins_w, ins_h, color, rng)
        gt_ins.append({"number": number, "color": color, "status": STATUS[color]})

    if not front:
        img = cv2.flip(img, 1)

    jitter = 0.035 * min(W, H)
    src = np.float32([[0, 0], [W, 0], [W, H], [0, H]])
    dst = src + rng.normal(0, jitter, size=(4, 2)).astype(np.float32)
    M = cv2.getPerspectiveTransform(src, dst)
    img = cv2.warpPerspective(img, M, (W, H), borderValue=(230, 230, 230))

    img = cv2.GaussianBlur(img, (3, 3), 0)
    noise = rng.normal(0, 4.0, img.shape)
    img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    k = 0.85 + 0.3 * rng.random()
    img = np.clip(img.astype(np.float32) * k, 0, 255).astype(np.uint8)

    gt = {
        "numbering": "front" if front else "back",
        "insulators": gt_ins,
        "seed": seed,
    }
    return img, gt

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="scene.png")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--back", action="store_true")
    ap.add_argument("--colors", default="black,brown,red,black")
    args = ap.parse_args()

    img, gt = render_pylon_scene(args.seed, front=not args.back,
                                 colors=args.colors.split(","))
    cv2.imwrite(args.out, img)
    print(json.dumps(gt, ensure_ascii=False, indent=1))
    return 0

if __name__ == "__main__":
    sys.exit(main())
