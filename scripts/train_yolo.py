import json
import sys
import time
from pathlib import Path
from ultralytics import YOLO

BASE = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data")
DATA_YAML = BASE / "dataset" / "data.yaml"
WEIGHTS = BASE / "yolo11n.pt"
RUNS_DIR = BASE / "runs"


def extract_metrics(metrics, names):
    out = {
        "mAP50": round(float(metrics.box.map50), 4),
        "mAP50_95": round(float(metrics.box.map), 4),
        "precision": round(float(metrics.box.mp), 4),
        "recall": round(float(metrics.box.mr), 4),
        "speed_ms": {k: round(float(v), 2) for k, v in metrics.speed.items()},
        "per_class": {},
    }
    for i, ap50 in enumerate(metrics.box.ap50):
        out["per_class"][names[i]] = {
            "AP50": round(float(ap50), 4),
            "AP50_95": round(float(metrics.box.ap[i]), 4),
        }
    return out


def main():
    imgsz = int(sys.argv[1]) if len(sys.argv) > 1 else 512
    epochs = int(sys.argv[2]) if len(sys.argv) > 2 else 45
    run_name = f"pipe_721_{imgsz}"

    t0 = time.time()
    model = YOLO(str(WEIGHTS))
    model.train(
        data=str(DATA_YAML),
        epochs=epochs,
        patience=12,
        imgsz=imgsz,
        batch=16,
        device="cpu",
        amp=False,
        workers=0,
        cache="ram",
        project=str(RUNS_DIR),
        name=run_name,
        exist_ok=True,
        degrees=20.0,
        fliplr=0.5,
        flipud=0.25,
        hsv_h=0.015,
        hsv_s=0.5,
        hsv_v=0.4,
        scale=0.4,
        translate=0.1,
        mosaic=0.7,
        close_mosaic=10,
        plots=True,
        verbose=True,
    )
    train_sec = round(time.time() - t0, 1)
    best_pt = RUNS_DIR / run_name / "weights" / "best.pt"
    best = YOLO(str(best_pt))

    val_m = best.val(
        data=str(DATA_YAML), split="val", imgsz=imgsz, device="cpu", workers=0, plots=True,
        project=str(RUNS_DIR), name=f"{run_name}_val", exist_ok=True,
    )
    test_m = best.val(
        data=str(DATA_YAML), split="test", imgsz=imgsz, device="cpu", workers=0, plots=True,
        project=str(RUNS_DIR), name=f"{run_name}_test", exist_ok=True,
    )
    summary = {
        "run_name": run_name,
        "imgsz": imgsz,
        "epochs_req": epochs,
        "train_sec": train_sec,
        "best_pt": str(best_pt),
        "val": extract_metrics(val_m, best.names),
        "test": extract_metrics(test_m, best.names),
    }
    out_json = RUNS_DIR / f"{run_name}_summary.json"
    out_json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n=== SUMMARY JSON ===")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
