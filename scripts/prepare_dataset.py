import csv
import json
import shutil
from pathlib import Path
import numpy as np
from PIL import Image

RAW_ROOT = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data\raw")
WORK_ROOT = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data\work")
IMG_DIR = WORK_ROOT / "images"
LBL_DIR = WORK_ROOT / "labels"

# 회차별 매핑 (폴더명 -> (접두사, 정상여부))
SESSIONS = [
    ("yolo_normal_20261216_162359", "s0_normal", True),
    ("yolo_normal_20261216_164700", "s1_def1", False),
    ("yolo_normal_20261216_165137", "s2_def2", False),
    ("yolo_normal_20261216_165706", "s3_def3", False),
]

STATIC_DIFF_THRESH = 1.8  # 연속 프레임 평균 밝기 차가 이보다 작으면 중복 정지컷으로 제외


def main():
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    LBL_DIR.mkdir(parents=True, exist_ok=True)
    (WORK_ROOT / "classes.txt").write_text("tape\nbolt\nhole\n", encoding="utf-8")

    done_path = WORK_ROOT / "done.json"
    done_set = set(json.loads(done_path.read_text(encoding="utf-8"))) if done_path.exists() else set()
    meta_map = {}

    total_raw = 0
    total_kept = 0
    kept_normal = 0
    kept_defect = 0

    for folder_name, prefix, is_normal in SESSIONS:
        src_dir = RAW_ROOT / folder_name
        if not src_dir.exists():
            print(f"[WARN] Missing: {src_dir}")
            continue
        imgs = sorted(src_dir.glob("*.jpg"))
        total_raw += len(imgs)

        # meta.csv 읽기
        csv_rows = {}
        meta_csv = src_dir / "meta.csv"
        if meta_csv.exists():
            with open(meta_csv, encoding="utf-8") as f:
                for r in csv.DictReader(f):
                    csv_rows[r["filename"]] = r

        prev_gray = None
        sess_kept = 0
        sess_skip = 0
        for p in imgs:
            im = Image.open(p).convert("L")
            arr = np.asarray(im, dtype=np.float32)
            if prev_gray is not None:
                diff = float(np.abs(arr - prev_gray).mean())
                if diff < STATIC_DIFF_THRESH:
                    sess_skip += 1
                    continue
            prev_gray = arr
            sess_kept += 1
            out_stem = f"{prefix}_{sess_kept:04d}"
            out_img = IMG_DIR / f"{out_stem}.jpg"
            out_lbl = LBL_DIR / f"{out_stem}.txt"
            if not out_img.exists():
                shutil.copy2(p, out_img)
            if is_normal:
                if not out_lbl.exists():
                    out_lbl.write_text("", encoding="utf-8")
                done_set.add(out_stem)
                kept_normal += 1
            else:
                kept_defect += 1

            row = csv_rows.get(p.name, {})
            meta_map[out_stem] = {
                "session": prefix,
                "is_normal": is_normal,
                "src": f"{folder_name}/{p.name}",
                "tof_mm": row.get("tof_mm", ""),
                "roll_deg": row.get("roll_deg", ""),
            }
            total_kept += 1

        print(f"{folder_name} ({prefix}): raw={len(imgs)}, kept={sess_kept}, static_skipped={sess_skip}")

    done_path.write_text(json.dumps(sorted(done_set), ensure_ascii=False, indent=2), encoding="utf-8")
    (WORK_ROOT / "meta.json").write_text(json.dumps(meta_map, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nTOTAL: raw={total_raw} -> kept={total_kept} (normal_auto_done={kept_normal}, defect_to_label={kept_defect})")


if __name__ == "__main__":
    main()
