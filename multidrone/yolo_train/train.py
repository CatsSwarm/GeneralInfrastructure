#!/usr/bin/env python3
"""Fine-tune the VisDrone YOLO11s on the synthetic aqaba dataset.

  ~/.local/share/catswarm/yolo-cuda/bin/python train.py [--epochs 30] [--batch 16]

Starts from weights/visdrone_yolo11s.pt (aerial backbone); the detection head
is rebuilt for the dataset's classes (air_defense_radar, air_defense_launcher,
human). The best checkpoint is copied to weights/aqaba_yolo11s.pt.
"""
from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from yolo_config import AQABA_YOLO_WEIGHTS, VISDRONE_YOLO_WEIGHTS, YOLO_IMGSZ  # noqa: E402

DEFAULT_DATA = Path.home() / ".local/share/catswarm/yolo_dataset/data.yaml"
OUTPUT_WEIGHTS = AQABA_YOLO_WEIGHTS


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=str(DEFAULT_DATA))
    ap.add_argument("--base", default=str(VISDRONE_YOLO_WEIGHTS), help="starting checkpoint")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--imgsz", type=int, default=YOLO_IMGSZ)
    ap.add_argument("--device", default="0")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--project", default=str(Path.home() / ".local/share/catswarm/yolo_runs"))
    ap.add_argument("--name", default="aqaba")
    ap.add_argument("--out", default=str(OUTPUT_WEIGHTS), help="where to copy best.pt")
    ap.add_argument("--resume", action="store_true", help="continue the run's weights/last.pt")
    args = ap.parse_args()

    from ultralytics import YOLO

    if args.resume:
        last = Path(args.project) / args.name / "weights" / "last.pt"
        results = YOLO(str(last)).train(resume=True)
        return _publish(Path(results.save_dir) if results else last.parent.parent, Path(args.out))

    model = YOLO(args.base)
    results = model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        workers=args.workers,
        project=args.project,
        name=args.name,
        exist_ok=True,
        patience=20,
        # Top-down views have no "up": vertical flips are as valid as horizontal ones.
        flipud=0.5,
        fliplr=0.5,
        close_mosaic=10,
        plots=True,
    )
    return _publish(Path(results.save_dir), Path(args.out))


def _publish(run_dir: Path, out: Path) -> int:
    best = run_dir / "weights" / "best.pt"
    if not best.is_file():
        print(f"train: no best.pt in {best.parent}", file=sys.stderr)
        return 1
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best, out)
    print(f"train: best checkpoint -> {out} (now the sim default, see yolo_config.py)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
