"""Take training photos position by position, moving the camera (or robot) by hand.

    python3 py/capture_positions.py --out captures/empty01 --exposure-us 8000 --gain 2.0

At each spot press Enter: a few photos are taken (--per-position). Type a short note before
Enter (e.g. "joint near", "tee left") and it is saved in positions.csv with the file names.
Type q to finish. Uses the same camera size and fixed exposure/white balance options as
vision.py, so photos match what the robot sees while inspecting.

Each photo's brightness is checked: very dark frames or large blown-out areas (LED glare on
the shiny duct) are reported so the settings can be fixed before taking the whole set.
File names are capture times (YYYYMMDD_HHMMSS_ffffff), which merge_datasets.py uses to keep a
shooting session in one split; with Enter between positions use its --session-gap 120.
"""
import argparse
import csv
import json
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision import camera_controls, camera_devices  # noqa: E402  same settings as inspection

SIZE = (640, 480)


class FakeCamera:
    """Synthetic frames for trying the script without a Pi camera (--fake)."""

    def __init__(self):
        import numpy as np
        self.np, self.n = np, 0

    def capture_array(self):
        self.n += 1
        frame = self.np.full((SIZE[1], SIZE[0], 3), 40 + 10 * (self.n % 5), self.np.uint8)
        frame[200:280, 300:340] = 255  # a small "glare" patch
        return frame

    def close(self):
        pass


def open_camera(args):
    if args.fake:
        return FakeCamera()
    from picamera2 import Picamera2

    cameras = camera_devices()
    if not 0 <= args.camera < len(cameras):
        raise ValueError(f"Camera {args.camera} unavailable. Run vision.py --list-cameras.")
    cam = Picamera2(args.camera)
    cam.configure(cam.create_video_configuration(main={"size": SIZE, "format": "RGB888"},
                                                buffer_count=3, queue=False,
                                                controls=camera_controls(args)))
    cam.start()
    time.sleep(1.0)  # let the sensor settle on the fixed settings
    return cam


def exposure_report(frame):
    gray = frame.mean(axis=2)
    mean = float(gray.mean())
    blown = float((gray >= 250).mean() * 100)
    notes = []
    if mean < 40:
        notes.append("too dark: raise exposure/gain or LED")
    elif mean > 200:
        notes.append("too bright: lower exposure/gain or LED")
    if blown > 5:
        notes.append(f"{blown:.0f}% blown out (glare)")
    return mean, blown, notes


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, required=True, help="session folder, e.g. captures/empty01")
    p.add_argument("--per-position", type=int, default=5)
    p.add_argument("--gap", type=float, default=0.3, help="seconds between photos at one spot")
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--exposure-us", type=int, help="fixed exposure (use the inspection value)")
    p.add_argument("--gain", type=float, help="fixed analogue gain (with --exposure-us)")
    p.add_argument("--awb-gains", help="fixed white balance red,blue e.g. 1.8,1.5")
    p.add_argument("--fake", action="store_true", help="no camera: synthetic frames for a dry run")
    args = p.parse_args()
    if not 1 <= args.per_position <= 50 or not 0 <= args.gap <= 5:
        p.error("--per-position 1..50, --gap 0..5")
    if args.exposure_us is not None and not 50 <= args.exposure_us <= 200000:
        p.error("exposure must be 50..200000 us")
    try:
        controls = camera_controls(args)
    except ValueError as e:
        p.error(str(e))
    if not args.exposure_us:
        print("warning: automatic exposure. Use the same --exposure-us/--gain as inspection.",
              file=sys.stderr)

    import cv2

    args.out.mkdir(parents=True, exist_ok=True)
    settings = dict(size=list(SIZE), controls={k: list(v) if isinstance(v, tuple) else v
                                               for k, v in controls.items()})
    (args.out / "camera_settings.json").write_text(json.dumps(settings, indent=1), "utf-8")
    log_path = args.out / "positions.csv"
    new_log = not log_path.exists()
    cam = open_camera(args)
    position = total = 0
    try:
        with log_path.open("a", newline="", encoding="utf-8") as f:
            log = csv.writer(f)
            if new_log:
                log.writerow(["position", "file", "note", "brightness", "blown_pct"])
            print(f"Saving to {args.out}. Move the camera, then Enter (optionally type a note "
                  f"first). q = finish.")
            while True:
                try:
                    note = input(f"[position {position + 1}] > ").strip()
                except EOFError:
                    break
                if note.lower() in ("q", "quit"):
                    break
                position += 1
                warnings = set()
                for i in range(args.per_position):
                    frame = cam.capture_array()  # BGR byte order, as OpenCV expects
                    name = f"{datetime.now():%Y%m%d_%H%M%S_%f}.jpg"
                    if not cv2.imwrite(str(args.out / name), frame):
                        raise OSError(f"Cannot save {name}")
                    mean, blown, notes = exposure_report(frame)
                    warnings.update(notes)
                    log.writerow([position, name, note, f"{mean:.0f}", f"{blown:.1f}"])
                    total += 1
                    if i + 1 < args.per_position:
                        time.sleep(args.gap)
                f.flush()
                msg = f"  saved {args.per_position} photos (total {total}), brightness {mean:.0f}"
                print(msg + ("  WARNING: " + "; ".join(sorted(warnings)) if warnings else ""))
    finally:
        cam.close()
    print(f"done: {position} positions, {total} photos in {args.out}")


if __name__ == "__main__":
    main()
