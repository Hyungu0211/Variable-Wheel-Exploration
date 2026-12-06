"""Merge several YOLO datasets (e.g. Roboflow "YOLOv8"/"YOLO11" ZIP exports) into one dataset
with this project's class names, and make a fresh train/val/test split.

    python py/merge_datasets.py --map class_map.json --out merged  dsA/ dsB/ dsC/

class_map.json maps each source class name (case-insensitive) to one of our classes:
    {"Crack": "crack", "Debris": "deposit", "Deposit": "deposit", "Obstacle": "foreign"}
Source classes not in the map are dropped (check the "dropped" summary for typos). An image
whose boxes were all dropped is skipped, so one dataset full of e.g. roots does not flood the
set with background images; an image that keeps at least one box is kept. Images that had
no boxes at all are kept as background (negative) samples. With --keep-dropped, images whose
boxes were all dropped are kept too, as background: useful when the model mistakes joints,
seams or roots for cracks, because it then sees those shapes labelled as "no defect".

Roboflow augmented copies (name.rf.<hash>) are kept in the same split as their original,
so val/test are not leaked copies of training images. Photos from `vision.py --mode capture`
(named YYYYMMDD_HHMMSS_ffffff) are grouped into shooting sessions - a new session starts
after a gap of more than --session-gap seconds - and a whole session goes to one split,
because neighbouring frames are almost the same picture.
"""
import argparse
import hashlib
import json
import re
from datetime import datetime
import shutil
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml

CLASSES = ["crack", "deposit", "foreign", "rust"]  # index = YOLO id, matches dataset.example.yaml
IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def source_names(root):
    files = list(root.glob("data.yaml")) or list(root.glob("*.yaml"))
    if not files:
        sys.exit(f"{root}: no data.yaml")
    names = yaml.safe_load(files[0].read_text(encoding="utf-8"))["names"]
    return {int(k): str(v) for k, v in names.items()} if isinstance(names, dict) \
        else {i: str(v) for i, v in enumerate(names)}


def pairs(root):
    """Yield (image, label) for every image under root, whatever the folder layout."""
    for img in sorted(root.rglob("*")):
        if img.suffix.lower() not in IMAGE_EXT or "images" not in img.parts:
            continue
        parts = list(img.parts)
        i = len(parts) - 1 - parts[::-1].index("images")
        parts[i] = "labels"
        yield img, Path(*parts).with_suffix(".txt")


STAMP = re.compile(r"^(\d{8}_\d{6}_\d{6})")


def group_keys(items, gap):
    """Map each image to a split group: a capture session, or the original of a Roboflow copy."""
    keys, stamped = {}, []
    for img, _ in items:
        base = img.stem.split(".rf.")[0]
        m = STAMP.match(base)
        if m:
            stamped.append((datetime.strptime(m.group(1), "%Y%m%d_%H%M%S_%f"), img))
        else:
            keys[img] = base
    stamped.sort()
    session, last = None, None
    for t, img in stamped:
        if last is None or (t - last).total_seconds() > gap:
            session = f"session_{t:%Y%m%d_%H%M%S}"
        keys[img] = session
        last = t
    return keys


def split_of(key, val, test):
    h = int(hashlib.md5(key.encode("utf-8")).hexdigest()[:8], 16) / 0xFFFFFFFF
    return "test" if h < test else "val" if h < test + val else "train"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sources", nargs="+", type=Path)
    p.add_argument("--map", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--val", type=float, default=0.1)
    p.add_argument("--test", type=float, default=0.1)
    p.add_argument("--keep-dropped", action="store_true",
                   help="keep images whose boxes were all dropped, as background samples")
    p.add_argument("--session-gap", type=float, default=10.0,
                   help="seconds between captures that start a new session")
    args = p.parse_args()
    cmap = {k.lower(): v for k, v in json.loads(args.map.read_text(encoding="utf-8")).items()}
    bad = set(cmap.values()) - set(CLASSES)
    if bad:
        sys.exit(f"--map targets must be one of {CLASSES}: {sorted(bad)}")
    if args.out.exists() and any(args.out.iterdir()):
        sys.exit(f"{args.out} is not empty")

    boxes, images, dropped, skipped = defaultdict(Counter), Counter(), Counter(), 0
    for n, root in enumerate(args.sources):
        names = source_names(root)
        print(f"[{n}] {root}: {names}")
        items = list(pairs(root))
        keys = group_keys(items, args.session_gap)
        sessions = len({k for k in keys.values() if k.startswith("session_")})
        if sessions:
            print(f"    {sessions} capture sessions found")
        for img, lab in items:
            lines = lab.read_text(encoding="utf-8").split("\n") if lab.is_file() else []
            out, lost = [], False
            for line in filter(str.strip, lines):
                cls, *coords = line.split()
                name = names.get(int(cls), cls)
                target = cmap.get(name.lower())
                if target is None:
                    dropped[name] += 1
                    lost = True
                    continue
                if len(coords) != 4:  # polygon (segmentation) label -> bounding box
                    xs, ys = [float(v) for v in coords[0::2]], [float(v) for v in coords[1::2]]
                    coords = [(min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2,
                              max(xs) - min(xs), max(ys) - min(ys)]
                    coords = [f"{v:.6f}" for v in coords]
                out.append(" ".join([str(CLASSES.index(target)), *coords]))
            if lost and not out and not args.keep_dropped:
                skipped += 1
                continue
            split = split_of(f"{n}/{keys[img]}", args.val, args.test)
            stem = f"s{n}_{img.stem}"
            for kind, data in (("images", None), ("labels", out)):
                d = args.out / kind / split
                d.mkdir(parents=True, exist_ok=True)
                if data is None:
                    shutil.copy2(img, d / f"{stem}{img.suffix.lower()}")
                else:
                    (d / f"{stem}.txt").write_text("\n".join(data) + ("\n" if data else ""),
                                                   encoding="utf-8")
            images[split] += 1
            for line in out:
                boxes[split][CLASSES[int(line.split()[0])]] += 1

    (args.out / "data.yaml").write_text(yaml.safe_dump({
        "path": str(args.out.resolve()), "train": "images/train", "val": "images/val",
        "test": "images/test", "names": dict(enumerate(CLASSES))}, sort_keys=False), encoding="utf-8")
    for split in ("train", "val", "test"):
        print(f"{split:5}: {images[split]:5} images  " +
              "  ".join(f"{c} {boxes[split][c]}" for c in CLASSES))
    if dropped:
        print("dropped source classes (not in map): " +
              ", ".join(f"{k} {v}" for k, v in dropped.most_common()))
    print(f"skipped images that only had dropped classes: {skipped}")
    print(f"wrote {args.out / 'data.yaml'}")


if __name__ == "__main__":
    main()
