import json
import shutil
from collections import Counter
from pathlib import Path

WORK_ROOT = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data\work")
OUT_ROOT = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data\dataset")
IMG_DIR = WORK_ROOT / "images"
LBL_DIR = WORK_ROOT / "labels"
DONE_PATH = WORK_ROOT / "done.json"
CLASSES = ["tape", "bolt", "hole"]

done_set = set(json.loads(DONE_PATH.read_text(encoding="utf-8")))
imgs = sorted(IMG_DIR.glob("*.jpg"))
todo = [p.stem for p in imgs if p.stem not in done_set]
print(f"Total images: {len(imgs)}, Done: {len(imgs)-len(todo)}, Todo: {todo}")

# Clean output dirs
for sub in (
    "images/train", "images/val", "images/test",
    "labels/train", "labels/val", "labels/test",
):
    d = OUT_ROOT / sub
    if d.exists():
        for f in d.glob("*"):
            f.unlink()
    d.mkdir(parents=True, exist_ok=True)

# Block-stratified 70:20:10 split per session (avoid adjacent-frame leakage)
by_sess = {}
for p in imgs:
    sess = p.stem[:2]
    by_sess.setdefault(sess, []).append(p)

counts = {sp: {"imgs": 0, "boxes": Counter()} for sp in ("train", "val", "test")}

for sess, plist in sorted(by_sess.items()):
    n = len(plist)
    # val 20%: [20%..30%) + [70%..80%)
    val_idx = set(range(int(n * 0.20), int(n * 0.30))) | set(range(int(n * 0.70), int(n * 0.80)))
    # test 10%: [45%..55%) (train/val과 겹치지 않는 완전 독립 블록)
    test_idx = set(range(int(n * 0.45), int(n * 0.55))) - val_idx
    for i, p in enumerate(plist):
        if i in test_idx:
            split = "test"
        elif i in val_idx:
            split = "val"
        else:
            split = "train"
        shutil.copy2(p, OUT_ROOT / "images" / split / p.name)
        lp = LBL_DIR / f"{p.stem}.txt"
        dst_l = OUT_ROOT / "labels" / split / f"{p.stem}.txt"
        if lp.exists():
            shutil.copy2(lp, dst_l)
            for ln in lp.read_text(encoding="utf-8").splitlines():
                parts = ln.strip().split()
                if len(parts) == 5:
                    counts[split]["boxes"][int(parts[0])] += 1
        else:
            dst_l.write_text("", encoding="utf-8")
        counts[split]["imgs"] += 1

yaml_text = f"""path: {OUT_ROOT.as_posix()}
train: images/train
val: images/val
test: images/test

names:
  0: tape
  1: bolt
  2: hole
"""
(OUT_ROOT / "data.yaml").write_text(yaml_text, encoding="utf-8")

tot = sum(counts[sp]["imgs"] for sp in ("train", "val", "test"))
for sp in ("train", "val", "test"):
    b = counts[sp]["boxes"]
    pct = counts[sp]["imgs"] / tot * 100
    print(f"{sp:5s}: imgs={counts[sp]['imgs']:3d} ({pct:4.1f}%), boxes={sum(b.values()):3d} ({ {CLASSES[k]: b[k] for k in range(3)} })")
print("Wrote:", OUT_ROOT / "data.yaml")
