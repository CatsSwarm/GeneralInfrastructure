#!/usr/bin/env python3
"""Pass/fail check of a trained aqaba YOLO against frames the training never saw.

  ~/.local/share/catswarm/yolo-cuda/bin/python check_model.py [--weights PT]

Exit 0 when every check passes, 1 otherwise. Eval set (yolo_train/eval/, in git):
  live_drone1_1814.jpg  real drone 1 camera frame: radar, launcher and ~7 people in view
  replica_rgb.jpg/.txt  same view re-rendered with a plain camera, with exact labels
  lowalt_empty/         0.3-3 m views of empty ground (must stay empty)
Plus mAP50 on the dataset's val split.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from yolo_config import AQABA_YOLO_WEIGHTS  # noqa: E402

EVAL = HERE / "eval"
DATA = Path.home() / ".local/share/catswarm/yolo_dataset/data.yaml"
CONF = 0.4


def boxes(model, path, conf=CONF):
    r = model.predict(str(path), conf=conf, verbose=False)[0]
    out = []
    for (x1, y1, x2, y2), c, s in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist()):
        h, w = r.orig_shape
        out.append((model.names[int(c)], float(s), (x1, y1, x2, y2), (x2 - x1) * (y2 - y1) / (w * h)))
    return out


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", default=str(AQABA_YOLO_WEIGHTS))
    ap.add_argument("--skip-val", action="store_true")
    args = ap.parse_args()

    from ultralytics import YOLO

    model = YOLO(args.weights)
    results: list[tuple[str, bool, str]] = []

    live = boxes(model, EVAL / "live_drone1_1814.jpg")
    count = {k: sum(1 for b in live if b[0] == k) for k in ("air_defense_radar", "air_defense_launcher", "human")}
    huge = [b for b in live if b[3] > 0.6]
    ok = count["air_defense_radar"] >= 1 and count["air_defense_launcher"] >= 1 and count["human"] >= 3 and not huge
    results.append(("live drone 1 frame", ok, f"found {count}, frame-filling boxes {len(huge)} "
                    "(need radar>=1, launcher>=1, human>=3)"))

    names = model.names
    labels = []
    for ln in (EVAL / "replica_rgb.txt").read_text().split("\n"):
        if ln.strip():
            c, x, y, w, h = map(float, ln.split())
            labels.append((names[int(c)], ((x - w / 2) * 640, (y - h / 2) * 640, (x + w / 2) * 640, (y + h / 2) * 640)))
    pred = boxes(model, EVAL / "replica_rgb.jpg")
    hit = sum(1 for cls, box in labels if any(p[0] == cls and iou(p[2], box) >= 0.5 for p in pred))
    results.append(("replica recall", hit >= 0.8 * len(labels), f"{hit}/{len(labels)} labels matched (need 80%)"))

    frames = sorted((EVAL / "lowalt_empty").glob("*.jpg"))
    noisy = [f.name for f in frames if boxes(model, f)]
    big = [f.name for f in frames if any(b[3] > 0.5 for b in boxes(model, f, conf=0.25))]
    results.append(("low-altitude empty", len(noisy) <= 1 and not big,
                    f"{len(noisy)}/{len(frames)} frames with boxes, {len(big)} with a >50% box (need <=1 and 0)"))

    if not args.skip_val and DATA.is_file():
        m = model.val(data=str(DATA), imgsz=640, batch=16, verbose=False, plots=False).box
        results.append(("val mAP50", m.map50 >= 0.85, f"mAP50={m.map50:.3f} mAP50-95={m.map:.3f} (need >=0.85)"))

    print(f"check_model: {args.weights}")
    for name, ok, detail in results:
        print(f"  {'PASS' if ok else 'FAIL'}  {name}: {detail}")
    passed = all(ok for _n, ok, _d in results)
    print("check_model: PASS" if passed else "check_model: FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
