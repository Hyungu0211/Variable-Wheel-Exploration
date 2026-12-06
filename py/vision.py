"""Pipe inspection on Raspberry Pi 5. Simulation needs only the standard library."""
import argparse
import ctypes as C
import json
import math
import os
import socket
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Order matches the C enum in c/ipc.h. rust was appended so older values keep their meaning.
KINDS = ("clear", "crack", "deposit", "foreign", "rust")
# Which detection the controller gets when several are in one frame: stop classes first.
PRIORITY = {"crack": 3, "foreign": 2, "rust": 1, "deposit": 1}
# Detection threshold, shared with the controller through PIPE_AI_CONF (same default as policy.c).
try:
    CONF = float(os.environ.get("PIPE_AI_CONF") or 0.35)
except ValueError:
    sys.exit("PIPE_AI_CONF must be a number such as 0.35")


class Detection(C.Structure):
    _fields_ = [("frame", C.c_uint64), ("captured_ms", C.c_uint64),
                ("kind", C.c_int32), ("simulated", C.c_int32),
                ("confidence", C.c_float), ("bbox", C.c_float * 4),
                ("reserved", C.c_uint32)]


class Publisher:
    def __init__(self):
        libname = "pipeipc.dll" if os.name == "nt" else "libpipeipc.so"
        self.lib = C.CDLL(str(ROOT / "build" / libname))
        self.lib.ipc_clock_ms.restype = C.c_uint64
        self.lib.ipc_publish.argtypes = [C.POINTER(Detection)]
        self.lib.ipc_publish.restype = C.c_int
        if C.sizeof(Detection) != 48:
            raise RuntimeError("Unexpected IPC ABI")
        self.frame = 0

    def send(self, stamp, kind=0, confidence=0.0, bbox=(0, 0, 0, 0), simulated=True):
        # The frame number advances only when the result was actually written, so a busy
        # semaphore does not create a gap that resets the controller's two-frame check.
        det = Detection(self.frame + 1, stamp, kind, int(simulated), confidence,
                        (C.c_float * 4)(*bbox), 0)
        for _ in range(3):
            if self.lib.ipc_publish(C.byref(det)) == 0:
                self.frame += 1
                return True
            time.sleep(0.002)
        return False


def simulation(pub, args):
    print("SIM AI:", args.scene, flush=True)
    while True:
        kind = KINDS.index(args.scene)
        if args.scene_file:
            try:
                kind = KINDS.index(args.scene_file.read_text(encoding="utf-8").strip())
            except (ValueError, OSError):
                time.sleep(0.1)
                continue
        stamp = pub.lib.ipc_clock_ms()
        pub.send(stamp, kind, 0.95 if kind else 0, simulated=True)
        time.sleep(1 / args.fps)


def check_names(names, mapping):
    ids = {int(i): mapping.get(str(label), str(label)) for i, label in names.items()}
    found = set(ids.values())
    if not {"crack", "foreign"} <= found:
        raise ValueError(f"Model needs crack and foreign labels (stop classes) or a --labels "
                         f"mapping: {names}")
    for label in ("deposit", "rust"):
        if label not in found:
            print(f"warning: model has no '{label}' label; it will never be reported",
                  file=sys.stderr)
    return ids


def camera_devices():
    from picamera2 import Picamera2

    cameras = Picamera2.global_camera_info()
    if not cameras:
        raise RuntimeError("No camera detected. Check the CSI cable and rpicam-hello --list-cameras.")
    return cameras


def camera_controls(args):
    """Fixed exposure/white balance so training photos and live frames look the same.

    Defect colours (rust) are judged by colour, so automatic exposure and white balance
    would make the same defect look different between data collection and inspection.
    Without these options the camera keeps its automatic settings.
    """
    controls = {}
    if args.exposure_us:
        controls.update(AeEnable=False, ExposureTime=args.exposure_us,
                        AnalogueGain=args.gain or 1.0)
    elif args.gain:
        raise ValueError("--gain needs --exposure-us")
    if args.awb_gains:
        try:
            red, blue = (float(v) for v in args.awb_gains.split(","))
        except ValueError:
            raise ValueError("--awb-gains must be red,blue e.g. 1.8,1.5") from None
        controls.update(AwbEnable=False, ColourGains=(red, blue))
    return controls


def capture_dataset(args):
    """Save training photos with the same camera settings used during inspection."""
    import cv2

    args.out.mkdir(parents=True, exist_ok=True)
    settings = dict(size=[640, 480], controls={k: list(v) if isinstance(v, tuple) else v
                                               for k, v in camera_controls(args).items()})
    (args.out / "camera_settings.json").write_text(json.dumps(settings, indent=1), "utf-8")
    from picamera2 import Picamera2

    cameras = camera_devices()
    if not 0 <= args.camera < len(cameras):
        raise ValueError(f"Camera {args.camera} unavailable. Run with --list-cameras.")
    cam = Picamera2(args.camera)
    saved = 0
    try:
        cam.configure(cam.create_video_configuration(main={"size": (640, 480), "format": "RGB888"},
                                                    buffer_count=3, queue=False,
                                                    controls=camera_controls(args)))
        cam.start()
        while args.count <= 0 or saved < args.count:
            frame = cam.capture_array()  # BGR byte order, as OpenCV expects
            name = f"{datetime.now():%Y%m%d_%H%M%S_%f}.jpg"
            if not cv2.imwrite(str(args.out / name), frame):
                raise OSError("Cannot save capture")
            saved += 1
            print("saved", name, flush=True)
            time.sleep(args.interval)
    finally:
        cam.close()


def detect_camera(pub, args):
    import cv2
    from picamera2 import Picamera2
    from ultralytics import YOLO

    cameras = camera_devices()
    if not 0 <= args.camera < len(cameras):
        raise ValueError(f"Camera {args.camera} unavailable. Run with --list-cameras.")
    if not args.model or not args.model.exists():
        raise ValueError("--model must point to trained NCNN model directory")
    model = YOLO(str(args.model), task="detect")
    mapping = json.loads(args.labels.read_text(encoding="utf-8")) if args.labels else {}
    names = check_names(model.names, mapping)
    args.events.mkdir(parents=True, exist_ok=True)
    last_saved = 0
    prev_kind = 0
    if args.preview:
        args.preview.parent.mkdir(parents=True, exist_ok=True)
    cam = Picamera2(args.camera)
    start = time.monotonic()
    try:
        cam.configure(cam.create_video_configuration(main={"size": (640, 480), "format": "RGB888"},
                                                    buffer_count=3, queue=False,
                                                    controls=camera_controls(args)))
        cam.start()
        while True:
            # Capture the first fresh frame from this request. Use call-start as
            # a conservative timestamp on the same monotonic clock used by C.
            stamp = pub.lib.ipc_clock_ms()
            frame = cam.capture_array()
            result = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
            candidates = []
            for box in result.boxes:
                label = names[int(box.cls.item())]
                if label in KINDS[1:]:
                    score = float(box.conf.item())
                    coords = box.xyxyn[0].tolist()
                    candidates.append((PRIORITY[label], score, KINDS.index(label), coords))
            if candidates:
                _, score, kind, coords = max(candidates, key=lambda c: (c[0], c[1]))
            else:
                score, kind, coords = 0.0, 0, (0, 0, 0, 0)
            pub.send(stamp, kind, score, coords, simulated=False)
            now = time.monotonic()
            save = kind and (kind != prev_kind or now - last_saved >= 2)
            if args.preview or save:
                annotated = result.plot()
            if args.preview:
                tmp = args.preview.with_suffix(".tmp.jpg")
                if cv2.imwrite(str(tmp), annotated):
                    os.replace(tmp, args.preview)
            if save:
                ts = datetime.now().astimezone()
                filename = f"{ts:%Y%m%d_%H%M%S_%f}_{KINDS[kind]}.jpg"
                if not cv2.imwrite(str(args.events / filename), annotated):
                    raise OSError("Cannot save event image")
                with (args.events / "events.jsonl").open("a", encoding="utf-8") as file:
                    print(json.dumps(dict(time=ts.isoformat(), frame=pub.frame, label=KINDS[kind],
                                          confidence=score, bbox=coords, image=filename)), file=file)
                last_saved = now
            prev_kind = kind
            if pub.frame % 10 == 0:
                print(f"mean FPS={pub.frame / (now - start):.2f}", flush=True)
    finally:
        cam.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["sim", "camera", "capture"], default="sim")
    parser.add_argument("--list-cameras", action="store_true", help="list Picamera2 indices and exit")
    parser.add_argument("--camera", type=int, default=0, help="index from --list-cameras (default 0)")
    parser.add_argument("--scene", choices=KINDS, default="clear")
    parser.add_argument("--scene-file", type=Path)
    parser.add_argument("--fps", type=float, default=4)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--labels", type=Path)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--conf", type=float, default=CONF,
                        help="detection threshold (default PIPE_AI_CONF or 0.35); keep it equal "
                             "to the controller's PIPE_AI_CONF")
    parser.add_argument("--events", type=Path, default=Path("events"))
    parser.add_argument("--preview", type=Path, help="latest annotated .jpg for optional viewer")
    parser.add_argument("--exposure-us", type=int, help="fixed exposure time in microseconds")
    parser.add_argument("--gain", type=float, help="fixed analogue gain (with --exposure-us)")
    parser.add_argument("--awb-gains", help="fixed white balance red,blue gains e.g. 1.8,1.5")
    parser.add_argument("--out", type=Path, default=Path("captures"), help="capture mode folder")
    parser.add_argument("--interval", type=float, default=0.5, help="capture mode seconds")
    parser.add_argument("--count", type=int, default=0, help="capture mode photos, 0 = until Ctrl+C")
    args = parser.parse_args()
    if args.list_cameras:
        for index, device in enumerate(camera_devices()):
            print(f"{index}: {device.get('Model', '?')}  {device.get('Id', '')}")
        return
    if args.camera < 0:
        parser.error("camera index must be nonnegative")
    if not math.isfinite(args.fps) or not 0 < args.fps <= 60:
        parser.error("fps must be in (0,60]")
    if not 0.05 <= args.conf <= 0.95:
        parser.error("--conf must be in [0.05, 0.95]")
    if args.exposure_us is not None and not 50 <= args.exposure_us <= 200000:
        parser.error("exposure must be 50..200000 us")
    if not math.isfinite(args.interval) or args.interval < 0:
        parser.error("interval must be >= 0")
    if args.mode == "capture":
        capture_dataset(args)
        return
    # Hold a local-only singleton guard so two publishers cannot interleave frames.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as guard:
        guard.bind(("127.0.0.1", 43772))
        pub = Publisher()
        if args.mode == "sim":
            simulation(pub, args)
        else:
            detect_camera(pub, args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        sys.exit(str(exc))
