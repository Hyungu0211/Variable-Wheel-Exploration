#!/usr/bin/env python3
"""
배관 탐사 로봇 v5 — C 하드웨어 제어(libpipehw.so) + Python YOLO11n(NCNN) 실시간 검출 웹 서버.

[역할 분리 — 캡스톤 설계 조건 준수]
  - C 계층 (build/libpipehw.so, build/libpipeipc.so):
      * Dynamixel AX-12+ 주행 모터 제어 및 전압·온도·속도 조회 (DynamixelSDK C)
      * PCA9685 16ch PWM 캠 서보 제어 (Linux I2C_RDWR)
      * VL53L1X ToF 거리 센서 & MPU6050 IMU Roll 센서 측정 (Linux I2C_RDWR, ST ULD)
      * 공유메모리 IPC (Detection 48B)
  - Python 계층 (이 파일):
      * IMX708 카메라 스트리밍 및 YOLO11n (512 NCNN) 실시간 결함 추론·검출
      * 웹 조종 UI 및 데이터 연속 수집 (하드웨어 직접 I/O 코드 없음)
"""

import csv
import ctypes as C
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
LIB_HW_PATH = ROOT / "build" / "libpipehw.so"
LIB_IPC_PATH = ROOT / "build" / "libpipeipc.so"
CAL_PATH = ROOT / "cam_cal.json"
CAPTURE_DIR = ROOT / "captures"
MODEL_NCNN = ROOT / "models" / "pipe_512_ncnn_model"
MODEL_PT = ROOT / "models" / "pipe_512.pt"

DXL_PORT = b"/dev/ttyUSB0"
DXL_BAUD = 1000000
I2C_DEV = b"/dev/i2c-1"
CH_L = 8
CH_R = 9
US_EXT = 2000
US_RET = 1000
LEFT_GAIN = 1.08
CAM_MAX_PCT = 100.0
WATCHDOG_SEC = 0.65
CAM_JOG_WATCHDOG = 0.45

DEFAULT_CAL = {
    "t_ext_L": 14.35, "t_ret_L": 12.60,
    "t_ext_R": 16.16, "t_ret_R": 17.50,
    "pos_L": 0.0, "pos_R": 0.0,
    "imu_balance": True,
}


def load_cal():
    d = dict(DEFAULT_CAL)
    if CAL_PATH.exists():
        try:
            d.update(json.loads(CAL_PATH.read_text(encoding="utf-8")))
        except Exception:
            pass
    return d


def save_cal(d):
    CAL_PATH.write_text(json.dumps(d, ensure_ascii=False, indent=2), encoding="utf-8")


# --- C 공유 라이브러리 바인딩 (하드웨어 제어는 100% C에서 수행) ---
class HwTelem(C.Structure):
    _fields_ = [
        ("dxl_ok", C.c_int32),
        ("tof_ok", C.c_int32),
        ("imu_ok", C.c_int32),
        ("pca_ok", C.c_int32),
        ("v1", C.c_float),
        ("v2", C.c_float),
        ("t1", C.c_int32),
        ("t2", C.c_int32),
        ("s1", C.c_int32),
        ("s2", C.c_int32),
        ("roll_deg", C.c_float),
        ("roll_valid", C.c_int32),
        ("tof_mm", C.c_int32),
        ("tof_status", C.c_int32),
        ("tof_valid", C.c_int32),
    ]


class Detection(C.Structure):
    _fields_ = [
        ("frame", C.c_uint64),
        ("captured_ms", C.c_uint64),
        ("kind", C.c_int32),
        ("simulated", C.c_int32),
        ("confidence", C.c_float),
        ("bbox", C.c_float * 4),
        ("reserved", C.c_uint32),
    ]


class CHardwareBridge:
    """C 공유 라이브러리(libpipehw.so) 호출 전용 래퍼."""

    def __init__(self):
        self.lib = C.CDLL(str(LIB_HW_PATH))
        self.lib.hw_init.argtypes = [C.c_char_p, C.c_int, C.c_char_p]
        self.lib.hw_init.restype = C.c_int
        self.lib.hw_drive.argtypes = [C.c_int, C.c_int]
        self.lib.hw_drive.restype = C.c_int
        self.lib.hw_stop_dxl.argtypes = []
        self.lib.hw_stop_dxl.restype = C.c_int
        self.lib.hw_pca_set_us.argtypes = [C.c_int, C.c_int]
        self.lib.hw_pca_set_us.restype = C.c_int
        self.lib.hw_pca_off.argtypes = [C.c_int]
        self.lib.hw_pca_off.restype = C.c_int
        self.lib.hw_pca_all_off.argtypes = [C.c_int, C.c_int]
        self.lib.hw_pca_all_off.restype = C.c_int
        self.lib.hw_read_telem.argtypes = [C.POINTER(HwTelem), C.c_int, C.c_int, C.c_int]
        self.lib.hw_read_telem.restype = C.c_int
        self.lib.hw_close.argtypes = []
        self.lib.hw_close.restype = None

        self.lib.hw_init(DXL_PORT, DXL_BAUD, I2C_DEV)

    def drive(self, l, r):
        return self.lib.hw_drive(int(l), int(r))

    def stop_dxl(self):
        return self.lib.hw_stop_dxl()

    def pca_set_us(self, ch, us):
        return self.lib.hw_pca_set_us(int(ch), int(us))

    def pca_off(self, ch):
        return self.lib.hw_pca_off(int(ch))

    def pca_all_off(self):
        return self.lib.hw_pca_all_off(CH_L, CH_R)

    def read_telem(self, dxl=1, imu=1, tof=1):
        t = HwTelem()
        self.lib.hw_read_telem(C.byref(t), int(dxl), int(imu), int(tof))
        return t

    def close(self):
        self.lib.hw_close()


class CIpcPublisher:
    """C 공유메모리 IPC(libpipeipc.so)로 YOLO 검출 결과 발행."""

    def __init__(self):
        self.lib = None
        self.frame = 0
        if LIB_IPC_PATH.exists():
            try:
                lib = C.CDLL(str(LIB_IPC_PATH))
                lib.ipc_clock_ms.restype = C.c_uint64
                lib.ipc_publish.argtypes = [C.POINTER(Detection)]
                lib.ipc_publish.restype = C.c_int
                if C.sizeof(Detection) == 48:
                    self.lib = lib
            except Exception as e:
                print("[IPC] load skipped:", e, file=sys.stderr)

    def publish(self, kind, conf, bbox):
        if self.lib is None:
            return
        self.frame += 1
        stamp = self.lib.ipc_clock_ms()
        det = Detection(
            self.frame, stamp, int(kind), 0, float(conf),
            (C.c_float * 4)(*bbox), 0,
        )
        self.lib.ipc_publish(C.byref(det))


class CameraStreamer:
    def __init__(self, width=800, height=600, fps=15):
        self.width = width
        self.height = height
        self.fps = fps
        self.frame = None
        self.frame_ts = 0.0
        self.frame_cnt = 0
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.stop_ev = threading.Event()
        self.proc = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        cmd = [
            "rpicam-vid",
            "-t", "0",
            "--codec", "mjpeg",
            "--width", str(self.width),
            "--height", str(self.height),
            "--framerate", str(self.fps),
            "--rotation", "180",
            "--nopreview",
            "-o", "-",
        ]
        while not self.stop_ev.is_set():
            try:
                self.proc = subprocess.Popen(
                    cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0
                )
                buf = bytearray()
                while not self.stop_ev.is_set():
                    chunk = self.proc.stdout.read(8192)
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while True:
                        s = buf.find(b"\xff\xd8")
                        if s == -1:
                            if len(buf) > 65536:
                                del buf[:-4]
                            break
                        e = buf.find(b"\xff\xd9", s + 2)
                        if e == -1:
                            if s > 0:
                                del buf[:s]
                            break
                        jpg = bytes(buf[s:e + 2])
                        del buf[:e + 2]
                        with self.cond:
                            self.frame = jpg
                            self.frame_ts = time.time()
                            self.frame_cnt += 1
                            self.cond.notify_all()
            except Exception:
                time.sleep(1.0)
            finally:
                if self.proc is not None:
                    try:
                        self.proc.terminate()
                        self.proc.wait(timeout=2)
                    except Exception:
                        pass
                    self.proc = None
            if not self.stop_ev.is_set():
                time.sleep(0.5)

    def get_frame(self):
        with self.lock:
            return self.frame, self.frame_cnt

    def wait_next_frame(self, last_cnt, timeout=1.5):
        with self.cond:
            self.cond.wait_for(lambda: self.frame_cnt != last_cnt or self.stop_ev.is_set(), timeout=timeout)
            return self.frame, self.frame_cnt

    def stop(self):
        self.stop_ev.set()
        if self.proc is not None:
            try:
                self.proc.terminate()
            except Exception:
                pass


class YoloDetector:
    """Pi 5 온보드 YOLO11n (512 NCNN/PT) 실시간 결함 추론 엔진."""

    def __init__(self, cam_streamer, ipc_pub):
        self.cam = cam_streamer
        self.ipc = ipc_pub
        self.lock = threading.Lock()
        self.enabled = False       # 안전 패치: 시작 시 OFF 대기 (버튼/Y키로 ON)
        self.conf = 0.35
        self.min_period = 0.20     # 안전 패치: ~5 FPS 상한 (발열·5V 전류 절반 이하)
        self.ready = False
        self.backend = "loading"
        self.model_name = ""
        self.names = {0: "tape", 1: "bolt", 2: "hole"}
        self.boxes = []
        self.infer_ms = 0.0
        self.fps = 0.0
        self.err = ""
        self.stop_ev = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _load_model(self):
        if MODEL_NCNN.exists():
            m = YOLO(str(MODEL_NCNN), task="detect")
            return m, "ncnn", MODEL_NCNN.name
        if MODEL_PT.exists():
            m = YOLO(str(MODEL_PT), task="detect")
            return m, "pytorch", MODEL_PT.name
        raise FileNotFoundError("학습된 모델(pipe_512_ncnn_model / pipe_512.pt) 없음")

    def _run(self):
        try:
            model, backend, mname = self._load_model()
            dummy = np.zeros((600, 800, 3), dtype=np.uint8)
            model.predict(dummy, imgsz=512, conf=0.35, verbose=False)
            with self.lock:
                self.backend = backend
                self.model_name = mname
                if hasattr(model, "names") and model.names:
                    self.names = dict(model.names)
                self.ready = True
            print(f"[YOLO] ready: {mname} ({backend}), classes={self.names}", flush=True)
        except Exception as e:
            with self.lock:
                self.err = str(e)
                self.backend = "error"
            print("[YOLO] init error:", e, file=sys.stderr, flush=True)
            return

        last_fcnt = -1
        while not self.stop_ev.is_set():
            with self.lock:
                en = self.enabled
                cf = self.conf
            if not en:
                with self.lock:
                    self.boxes = []
                    self.infer_ms = 0.0
                    self.fps = 0.0
                time.sleep(0.15)
                continue
            jpg, fcnt = self.cam.get_frame()
            if jpg is None or fcnt == last_fcnt:
                time.sleep(0.02)
                continue
            last_fcnt = fcnt
            arr = np.frombuffer(jpg, dtype=np.uint8)
            img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if img is None:
                continue
            h, w = img.shape[:2]
            t0 = time.monotonic()
            try:
                res = model.predict(img, imgsz=512, conf=cf, verbose=False)[0]
                dt_ms = (time.monotonic() - t0) * 1000.0
                dets = []
                best_det = None
                if res.boxes is not None and len(res.boxes) > 0:
                    xyxy = res.boxes.xyxy.cpu().numpy()
                    confs = res.boxes.conf.cpu().numpy()
                    clss = res.boxes.cls.cpu().numpy().astype(int)
                    for (x1, y1, x2, y2), sc, cid in zip(xyxy, confs, clss):
                        bx = [
                            round(float(max(0.0, x1 / w)), 4),
                            round(float(max(0.0, y1 / h)), 4),
                            round(float(min(1.0, x2 / w)), 4),
                            round(float(min(1.0, y2 / h)), 4),
                        ]
                        item = {
                            "cls": int(cid),
                            "name": self.names.get(int(cid), str(cid)),
                            "conf": round(float(sc), 3),
                            "bbox": bx,
                        }
                        dets.append(item)
                        if best_det is None or sc > best_det["conf"]:
                            best_det = item
                if best_det is not None:
                    self.ipc.publish(best_det["cls"] + 1, best_det["conf"], best_det["bbox"])
                else:
                    self.ipc.publish(0, 0.0, (0.0, 0.0, 0.0, 0.0))
                with self.lock:
                    self.boxes = dets
                    self.infer_ms = round(dt_ms, 1)
                    self.fps = round(1000.0 / max(1.0, dt_ms), 1)
            except Exception as e:
                with self.lock:
                    self.err = str(e)
                time.sleep(0.2)
            # 안전 패치: 프레임 간 휴식으로 CPU 발열·5V 전류 피크 제한 (~5 FPS 상한)
            elapsed = time.monotonic() - t0
            rest = self.min_period - elapsed
            if rest > 0.01:
                self.stop_ev.wait(rest)

    def set_config(self, enabled=None, conf=None):
        with self.lock:
            if enabled is not None:
                self.enabled = bool(enabled)
            if conf is not None:
                self.conf = max(0.10, min(0.95, float(conf)))

    def status_dict(self):
        with self.lock:
            return {
                "ready": self.ready,
                "enabled": self.enabled,
                "conf": round(self.conf, 2),
                "backend": self.backend,
                "model": self.model_name,
                "infer_ms": self.infer_ms,
                "fps": self.fps,
                "boxes": list(self.boxes),
                "err": self.err,
            }

    def stop(self):
        self.stop_ev.set()


class DataRecorder:
    """YOLO 학습 데이터용 연속 이미지 캡처 + C 센서 메타(CSV) 저장."""

    def __init__(self, cam_streamer, robot):
        self.cam = cam_streamer
        self.robot = robot
        self.lock = threading.Lock()
        self.active = False
        self.tag = "normal"
        self.interval = 0.5
        self.count = 0
        self.session_dir = None
        self.stop_ev = threading.Event()
        self.thread = None

    @staticmethod
    def _clean_tag(tag):
        s = re.sub(r"[^A-Za-z0-9_-]+", "_", str(tag or "normal").strip()).strip("_")
        return s[:32] or "normal"

    def start(self, tag="normal", interval=0.5):
        with self.lock:
            if self.active:
                return False, "이미 연속 촬영 중입니다"
            self.tag = self._clean_tag(tag)
            self.interval = max(0.15, min(5.0, float(interval)))
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.session_dir = CAPTURE_DIR / f"yolo_{self.tag}_{ts}"
            self.session_dir.mkdir(parents=True, exist_ok=True)
            self.count = 0
            self.active = True
            self.stop_ev.clear()
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
            return True, f"연속 촬영 시작 ({self.tag}, {self.interval:.1f}s)"

    def stop(self):
        with self.lock:
            if not self.active:
                return True, "대기 중"
            self.active = False
            self.stop_ev.set()
            cnt = self.count
            dname = self.session_dir.name if self.session_dir else ""
        if self.thread is not None:
            self.thread.join(timeout=1.5)
            self.thread = None
        return True, f"저장 완료 ({cnt}장 → {dname})"

    def _run(self):
        meta_path = self.session_dir / "meta.csv"
        last_fcnt = -1
        with open(meta_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "filename", "timestamp", "tag", "tof_mm", "tof_status",
                "roll_deg", "pos_L", "pos_R", "cmd_l", "cmd_r",
            ])
            f.flush()
            while not self.stop_ev.is_set():
                t0 = time.monotonic()
                jpg, fcnt = self.cam.get_frame()
                if jpg is not None and fcnt != last_fcnt:
                    last_fcnt = fcnt
                    with self.lock:
                        self.count += 1
                        idx = self.count
                        tag = self.tag
                        sdir = self.session_dir
                    fname = f"{tag}_{idx:05d}.jpg"
                    try:
                        (sdir / fname).write_bytes(jpg)
                        st = self.robot.status_dict(self.cam)
                        te = st.get("telem", {})
                        writer.writerow([
                            fname,
                            datetime.now().isoformat(timespec="milliseconds"),
                            tag,
                            te.get("tof_mm"),
                            te.get("tof_status"),
                            te.get("roll"),
                            st.get("pos_L"),
                            st.get("pos_R"),
                            st.get("cmd_l"),
                            st.get("cmd_r"),
                        ])
                        f.flush()
                    except Exception:
                        pass
                wait_s = max(0.02, self.interval - (time.monotonic() - t0))
                self.stop_ev.wait(wait_s)

    def status_dict(self):
        with self.lock:
            return {
                "active": self.active,
                "tag": self.tag,
                "interval": self.interval,
                "count": self.count,
                "dir": self.session_dir.name if self.session_dir else "",
            }


class RobotController:
    """모든 모터·서보·센서 제어는 C 라이브러리(CHardwareBridge)로 위임."""

    def __init__(self):
        self.hw = CHardwareBridge()
        self.dxl_lock = threading.Lock()
        self.cam_lock = threading.Lock()
        self.cmd_l = 0
        self.cmd_r = 0
        self.last_cmd_ts = 0.0
        self.moving = False
        self.cam_busy = False
        self.cam_abort = threading.Event()
        self.cam_msg = "대기"
        self.jog_dir = 0
        self.jog_last_ts = 0.0
        self.jog_tick_ts = 0.0
        self.jog_cal = None
        t = self.hw.read_telem(dxl=1, imu=1, tof=1)
        self.dxl_ok = bool(t.dxl_ok)
        self.telem = self._telem_to_dict(t)
        self.pi_temp = None
        self.pi_5v = None
        self.detector_ref = None
        self.stop_ev = threading.Event()
        threading.Thread(target=self._watchdog_loop, daemon=True).start()

    @staticmethod
    def _telem_to_dict(t):
        return {
            "v1": round(float(t.v1), 1),
            "v2": round(float(t.v2), 1),
            "t1": int(t.t1),
            "t2": int(t.t2),
            "s1": int(t.s1),
            "s2": int(t.s2),
            "roll": round(float(t.roll_deg), 2) if t.roll_valid else None,
            "tof_mm": int(t.tof_mm) if t.tof_valid else None,
            "tof_status": int(t.tof_status) if t.tof_valid else None,
            "tof_ok": bool(t.tof_ok),
            "hw_backend": "C (libpipehw.so)",
        }

    def drive(self, cmd_l, cmd_r):
        with self.dxl_lock:
            self.cmd_l = int(round(cmd_l))
            self.cmd_r = int(round(cmd_r))
            self.last_cmd_ts = time.monotonic()
            self.moving = (self.cmd_l != 0 or self.cmd_r != 0)
            self.hw.drive(self.cmd_l, self.cmd_r)

    def emergency_stop(self):
        self.cam_abort.set()
        with self.dxl_lock:
            self.cmd_l = 0
            self.cmd_r = 0
            self.moving = False
            self.hw.stop_dxl()
        with self.cam_lock:
            self._stop_jog_locked()
            self.hw.pca_all_off()

    def _stop_jog_locked(self):
        if self.jog_dir != 0:
            self._update_jog_pos_locked()
            self.jog_dir = 0
            self.hw.pca_all_off()
            if self.jog_cal is not None:
                save_cal(self.jog_cal)
                self.cam_msg = f"정지 ({self.jog_cal['pos_L']:.0f}% / {self.jog_cal['pos_R']:.0f}%)"
                self.jog_cal = None

    def _update_jog_pos_locked(self):
        if self.jog_dir == 0 or self.jog_cal is None:
            return
        now = time.monotonic()
        dt = max(0.0, now - self.jog_tick_ts)
        self.jog_tick_ts = now
        cal = self.jog_cal
        tL = cal["t_ext_L"] if self.jog_dir > 0 else cal["t_ret_L"]
        tR = cal["t_ext_R"] if self.jog_dir > 0 else cal["t_ret_R"]
        if tL:
            if (self.jog_dir > 0 and cal["pos_L"] < 100.0) or (self.jog_dir < 0 and cal["pos_L"] > 0.0):
                cal["pos_L"] = round(max(0.0, min(100.0, cal["pos_L"] + self.jog_dir * (dt / tL) * 100.0)), 1)
                if (self.jog_dir > 0 and cal["pos_L"] >= 100.0) or (self.jog_dir < 0 and cal["pos_L"] <= 0.0):
                    self.hw.pca_off(CH_L)
        if tR:
            if (self.jog_dir > 0 and cal["pos_R"] < 100.0) or (self.jog_dir < 0 and cal["pos_R"] > 0.0):
                cal["pos_R"] = round(max(0.0, min(100.0, cal["pos_R"] + self.jog_dir * (dt / tR) * 100.0)), 1)
                if (self.jog_dir > 0 and cal["pos_R"] >= 100.0) or (self.jog_dir < 0 and cal["pos_R"] <= 0.0):
                    self.hw.pca_off(CH_R)

    def cam_jog(self, direction):
        d = 1 if int(direction) > 0 else (-1 if int(direction) < 0 else 0)
        if self.cam_busy:
            self.cam_abort.set()
            return False, "자동 이동 중단 중"
        with self.cam_lock:
            if d == 0:
                self._stop_jog_locked()
                return True, self.cam_msg
            now = time.monotonic()
            if self.jog_dir != d:
                if self.jog_dir != 0:
                    self._stop_jog_locked()
                self.jog_cal = load_cal()
                self.jog_dir = d
                self.jog_tick_ts = now
                us = US_EXT if d > 0 else US_RET
                canL = (d > 0 and self.jog_cal["pos_L"] < 100.0) or (d < 0 and self.jog_cal["pos_L"] > 0.0)
                canR = (d > 0 and self.jog_cal["pos_R"] < 100.0) or (d < 0 and self.jog_cal["pos_R"] > 0.0)
                if canL:
                    self.hw.pca_set_us(CH_L, us)
                else:
                    self.hw.pca_off(CH_L)
                if canR:
                    self.hw.pca_set_us(CH_R, us)
                else:
                    self.hw.pca_off(CH_R)
                self.cam_msg = "실시간 확장 중..." if d > 0 else "실시간 수축 중..."
            else:
                self._update_jog_pos_locked()
            self.jog_last_ts = now
            return True, self.cam_msg

    def cam_move_async(self, target_pct):
        target_pct = max(0.0, min(CAM_MAX_PCT, float(target_pct)))
        with self.cam_lock:
            if self.jog_dir != 0:
                self._stop_jog_locked()
        if self.cam_busy:
            return False, "이미 캠 이동 중입니다"
        self.cam_abort.clear()
        self.cam_busy = True
        self.cam_msg = f"목표 {target_pct:.0f}% 이동 중..."
        threading.Thread(target=self._cam_worker, args=(target_pct,), daemon=True).start()
        return True, self.cam_msg

    def _cam_worker(self, target_pct):
        try:
            cal = load_cal()
            with self.cam_lock:
                while not self.cam_abort.is_set():
                    dL = target_pct - cal["pos_L"]
                    dR = target_pct - cal["pos_R"]
                    if abs(dL) < 0.2 and abs(dR) < 0.2:
                        break
                    sL = max(-10.0, min(10.0, dL))
                    sR = max(-10.0, min(10.0, dR))
                    tL = cal["t_ext_L"] if sL >= 0 else cal["t_ret_L"]
                    tR = cal["t_ext_R"] if sR >= 0 else cal["t_ret_R"]
                    if not tL or not tR:
                        self.cam_msg = "실측값(cam_cal.json) 없음"
                        break
                    durL = abs(sL) / 100.0 * tL
                    durR = abs(sR) / 100.0 * tR
                    dirL = 1 if sL >= 0 else -1
                    dirR = 1 if sR >= 0 else -1
                    runL = durL > 0.01
                    runR = durR > 0.01
                    if runL:
                        self.hw.pca_set_us(CH_L, US_EXT if dirL > 0 else US_RET)
                    if runR:
                        self.hw.pca_set_us(CH_R, US_EXT if dirR > 0 else US_RET)
                    t0 = time.monotonic()
                    doneL, doneR = not runL, not runR
                    eL, eR = 0.0, 0.0
                    while not (doneL and doneR):
                        dt = time.monotonic() - t0
                        if not doneL and dt >= durL:
                            self.hw.pca_off(CH_L)
                            doneL, eL = True, durL
                        if not doneR and dt >= durR:
                            self.hw.pca_off(CH_R)
                            doneR, eR = True, durR
                        if self.cam_abort.is_set():
                            self.hw.pca_all_off()
                            now2 = time.monotonic()
                            if not doneL:
                                eL = min(durL, now2 - t0)
                            if not doneR:
                                eR = min(durR, now2 - t0)
                            break
                        time.sleep(0.015)
                    if runL:
                        cal["pos_L"] = round(max(0.0, min(100.0, cal["pos_L"] + dirL * (eL / tL) * 100.0)), 1)
                    if runR:
                        cal["pos_R"] = round(max(0.0, min(100.0, cal["pos_R"] + dirR * (eR / tR) * 100.0)), 1)
                    save_cal(cal)
                self.hw.pca_all_off()
            self.cam_msg = "정지됨" if self.cam_abort.is_set() else f"완료 ({cal['pos_L']:.0f}% / {cal['pos_R']:.0f}%)"
        except Exception as e:
            self.hw.pca_all_off()
            self.cam_msg = f"오류: {e}"
        finally:
            self.cam_busy = False

    def _poll_pi_health(self):
        try:
            raw = Path("/sys/class/thermal/thermal_zone0/temp").read_text().strip()
            self.pi_temp = round(int(raw) / 1000.0, 1)
        except Exception:
            pass
        try:
            out = subprocess.check_output(
                ["vcgencmd", "pmic_read_adc", "EXT5V_V"], timeout=1.5, text=True
            )
            m = re.search(r"([0-9]+\.[0-9]+)V", out)
            if m:
                self.pi_5v = round(float(m.group(1)), 2)
        except Exception:
            pass
        # 안전 패치: 80°C 이상 과열 시 YOLO 자동 OFF로 셧다운 예방
        if self.pi_temp is not None and self.pi_temp >= 80.0 and self.detector_ref is not None:
            if self.detector_ref.enabled:
                self.detector_ref.set_config(enabled=False)

    def _watchdog_loop(self):
        last_telem = 0.0
        last_tof = 0.0
        last_pi = 0.0
        while not self.stop_ev.is_set():
            now = time.monotonic()
            with self.dxl_lock:
                if self.moving and (now - self.last_cmd_ts) > WATCHDOG_SEC:
                    self.cmd_l = 0
                    self.cmd_r = 0
                    self.moving = False
                    self.hw.stop_dxl()
            with self.cam_lock:
                if self.jog_dir != 0:
                    if (now - self.jog_last_ts) > CAM_JOG_WATCHDOG:
                        self._stop_jog_locked()
                    else:
                        self._update_jog_pos_locked()
            idle_cam = (not self.cam_busy and self.jog_dir == 0)
            do_telem = (now - last_telem >= 0.7)
            do_tof = (now - last_tof >= 0.2)
            if do_telem or (do_tof and idle_cam):
                if do_telem:
                    last_telem = now
                if do_tof and idle_cam:
                    last_tof = now
                t = self.hw.read_telem(
                    dxl=1 if do_telem else 0,
                    imu=1 if (do_telem and idle_cam) else 0,
                    tof=1 if (do_tof and idle_cam) else 0,
                )
                self.dxl_ok = bool(t.dxl_ok)
                self.telem = self._telem_to_dict(t)
            if now - last_pi >= 3.0:
                last_pi = now
                self._poll_pi_health()
            time.sleep(0.05)

    def status_dict(self, cam_streamer):
        cal = self.jog_cal if (self.jog_dir != 0 and self.jog_cal is not None) else load_cal()
        return {
            "dxl_ok": self.dxl_ok,
            "cmd_l": self.cmd_l,
            "cmd_r": self.cmd_r,
            "moving": self.moving,
            "telem": self.telem,
            "pi_temp": self.pi_temp,
            "pi_5v": self.pi_5v,
            "pos_L": cal["pos_L"],
            "pos_R": cal["pos_R"],
            "cam_max": CAM_MAX_PCT,
            "cam_busy": self.cam_busy,
            "cam_msg": self.cam_msg,
            "cam_frames": cam_streamer.frame_cnt,
        }

    def close(self):
        self.stop_ev.set()
        self.emergency_stop()
        self.hw.close()


HTML_PAGE = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>배관 탐사 로봇 v5 — C제어 + YOLO 실시간 탐지</title>
<style>
  body { font-family: 'Malgun Gothic', sans-serif; background:#111; color:#eee; margin:0; padding:14px; }
  .wrap { display:flex; gap:16px; flex-wrap:wrap; align-items:flex-start; }
  .cam { flex:1 1 640px; max-width:860px; position:relative; }
  .cam img { width:100%; border:2px solid #333; border-radius:8px; background:#000; display:block; }
  .cam canvas { position:absolute; top:2px; left:2px; width:calc(100% - 4px); height:calc(100% - 4px); pointer-events:none; border-radius:6px; }
  .hud-tof { position:absolute; top:12px; right:12px; background:rgba(0,0,0,0.75); border:1px solid #475569;
             border-radius:8px; padding:8px 12px; font-family:Consolas,monospace; font-size:15px; font-weight:bold;
             color:#38bdf8; pointer-events:none; }
  .hud-tof.warn { color:#fbbf24; border-color:#f59e0b; }
  .hud-tof.danger { color:#f87171; border-color:#ef4444; }
  .hud-rec { position:absolute; top:12px; left:12px; background:rgba(185,28,28,0.88); border:1px solid #fca5a5;
             border-radius:8px; padding:7px 12px; font-family:Consolas,monospace; font-size:14px; font-weight:bold;
             color:#fff; display:none; pointer-events:none; }
  .hud-rec.on { display:block; }
  .hud-yolo { position:absolute; bottom:12px; left:12px; background:rgba(0,0,0,0.75); border:1px solid #334155;
              border-radius:8px; padding:6px 10px; font-family:Consolas,monospace; font-size:13px; color:#cbd5e1; pointer-events:none; }
  .hud-yolo.alert { border-color:#f97316; color:#fed7aa; background:rgba(124,45,18,0.82); }
  .panel { width:340px; background:#1b1b1b; border:1px solid #333; border-radius:10px; padding:14px; }
  h2 { margin:0 0 8px 0; font-size:17px; color:#7dd3fc; }
  h3 { margin:12px 0 6px 0; font-size:13px; color:#cbd5e1; border-top:1px solid #333; padding-top:8px; }
  .grid { display:grid; grid-template-columns:repeat(3, 1fr); gap:6px; margin:6px 0; }
  button { padding:10px 8px; font-size:13px; font-weight:bold; border:none; border-radius:8px;
           background:#2b3440; color:#fff; cursor:pointer; user-select:none; }
  button:hover { background:#3b495c; }
  button.active { background:#0284c7; }
  button.rec-on { background:#dc2626; }
  button.stop { background:#dc2626; width:100%; padding:12px; font-size:15px; margin-top:6px; }
  button.stop:hover { background:#b91c1c; }
  .row { display:flex; gap:6px; margin:5px 0; align-items:center; }
  .row button { flex:1; }
  .stat { font-size:12px; line-height:1.65; background:#111; padding:8px 10px; border-radius:6px; font-family:Consolas,monospace; }
  .badge { display:inline-block; padding:2px 8px; border-radius:4px; font-size:12px; background:#334155; }
  .hint { font-size:11.5px; color:#94a3b8; margin-top:6px; line-height:1.5; }
  select { background:#111; color:#fff; border:1px solid #475569; border-radius:6px; padding:6px; font-size:12px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="cam">
    <img id="camImg" src="/stream.mjpg" alt="카메라 연결 중...">
    <canvas id="ov" width="800" height="600"></canvas>
    <div id="hudRec" class="hud-rec">● REC</div>
    <div id="hudTof" class="hud-tof">ToF: 측정 중...</div>
    <div id="hudYolo" class="hud-yolo">YOLO 준비 중...</div>
  </div>
  <div class="panel">
    <h2>배관 탐사 로봇 v5 <span id="driveBadge" class="badge">정지</span></h2>
    <div class="stat" id="stat">연결 중...</div>

    <h3>YOLO 결함 실시간 검출 (Pi 5, ~5 FPS 저발열)</h3>
    <div class="row">
      <button id="btnYolo" onclick="toggleYolo()">Y: YOLO OFF</button>
      <span style="font-size:12px;">신뢰도</span>
      <input id="confSlider" type="range" min="0.15" max="0.80" step="0.05" value="0.35" style="width:95px;"
             oninput="setConf(this.value)">
      <span id="confVal" style="min-width:34px;font-family:Consolas;font-size:12px;">0.35</span>
    </div>

    <h3>주행 속도 (1 ~ 4) & 키보드 주행</h3>
    <div class="row">
      <button id="sp300" onclick="setSpeed(300)">1:300</button>
      <button id="sp500" class="active" onclick="setSpeed(500)">2:500</button>
      <button id="sp700" onclick="setSpeed(700)">3:700</button>
      <button id="sp900" onclick="setSpeed(900)">4:900</button>
    </div>
    <div class="grid">
      <div></div>
      <button id="btnW" onmousedown="startKey('w')" onmouseup="stopKey('w')" onmouseleave="stopKey('w')">W 전진</button>
      <div></div>
      <button id="btnA" onmousedown="startKey('a')" onmouseup="stopKey('a')" onmouseleave="stopKey('a')">A 좌회전</button>
      <button id="btnS" onmousedown="startKey('s')" onmouseup="stopKey('s')" onmouseleave="stopKey('s')">S 후진</button>
      <button id="btnD" onmousedown="startKey('d')" onmouseup="stopKey('d')" onmouseleave="stopKey('d')">D 우회전</button>
    </div>
    <button class="stop" onclick="estop()">SPACE — 즉시 비상 정지</button>

    <h3>캠 바퀴 확장 (0 ~ 100%, C PCA9685)</h3>
    <div class="row">
      <input id="camSlider" type="range" min="0" max="100" step="5" value="25" style="flex:1;"
             oninput="document.getElementById('camVal').textContent=this.value+'%'">
      <span id="camVal" style="min-width:40px;text-align:right;font-weight:700;font-size:13px;">25%</span>
      <button style="flex:0 0 auto;padding:7px 12px;background:#238636;"
              onclick="camGo(Number(document.getElementById('camSlider').value))">이동</button>
    </div>
    <div class="row">
      <button id="btnQ" onmousedown="startJog(-1)" onmouseup="stopJog()" onmouseleave="stopJog()">Q: 수축(꾹)</button>
      <button id="btnE" onmousedown="startJog(1)" onmouseup="stopJog()" onmouseleave="stopJog()">E: 확장(꾹)</button>
      <button onclick="camGo(0)" style="flex:0.7;">0%</button>
      <button onclick="camGo(100)" style="flex:0.7;">100%</button>
    </div>

    <h3>데이터 수집 (연속 촬영)</h3>
    <div class="row">
      <select id="recTag" style="flex:1.3;" onchange="this.blur()">
        <option value="normal" selected>normal</option>
        <option value="tape">tape</option>
        <option value="bolt">bolt</option>
        <option value="hole">hole</option>
        <option value="mixed">mixed</option>
      </select>
      <select id="recInterval" style="flex:0.8;" onchange="this.blur()">
        <option value="0.3">0.3s</option>
        <option value="0.5" selected>0.5s</option>
        <option value="1.0">1.0s</option>
      </select>
      <button id="btnRec" onclick="toggleRec()" style="flex:1.1;">R: 촬영</button>
      <button onclick="capture()" style="flex:0.7;">C: 1장</button>
    </div>
    <div id="recInfo" class="hint" style="color:#cbd5e1;">대기 중</div>
  </div>
</div>

<script>
const LEFT_GAIN = 1.08;
const CLS_COL = {0: '#f97316', 1: '#38bdf8', 2: '#22c55e'};
let baseSpeed = 500;
let activeKey = null;
let driveTimer = null;
let yoloEnabled = false;

function setSpeed(s) {
  baseSpeed = s;
  ['300','500','700','900'].forEach(v => document.getElementById('sp'+v).classList.toggle('active', Number(v)===s));
}
function sendDrive(l, r) {
  fetch('/api/drive', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({l, r})}).catch(()=>{});
}
function computeLR(k) {
  if (k === 'w') return [Math.round(baseSpeed * LEFT_GAIN), baseSpeed];
  if (k === 's') return [-Math.round(baseSpeed * LEFT_GAIN), -baseSpeed];
  if (k === 'a') return [-Math.round(baseSpeed * 0.7), Math.round(baseSpeed * 0.7)];
  if (k === 'd') return [Math.round(baseSpeed * 0.7), -Math.round(baseSpeed * 0.7)];
  return [0, 0];
}
function highlight(k) {
  ['w','a','s','d'].forEach(x => {
    const el = document.getElementById('btn' + x.toUpperCase());
    if (el) el.classList.toggle('active', x === k);
  });
}
function startKey(k) {
  if (activeKey === k) return;
  activeKey = k; highlight(k);
  const [l, r] = computeLR(k); sendDrive(l, r);
  if (driveTimer) clearInterval(driveTimer);
  driveTimer = setInterval(() => { if (activeKey) { const [cl, cr] = computeLR(activeKey); sendDrive(cl, cr); } }, 200);
}
function stopKey(k) {
  if (k && activeKey !== k) return;
  activeKey = null; highlight(null);
  if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
  sendDrive(0, 0);
}
let jogDir = 0, jogTimer = null;
function sendJog(dir) {
  fetch('/api/cam_jog', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({dir})}).catch(()=>{});
}
function startJog(dir) {
  if (jogDir === dir) return;
  jogDir = dir;
  document.getElementById('btnE').classList.toggle('active', dir === 1);
  document.getElementById('btnQ').classList.toggle('active', dir === -1);
  sendJog(dir);
  if (jogTimer) clearInterval(jogTimer);
  jogTimer = setInterval(() => { if (jogDir !== 0) sendJog(jogDir); }, 180);
}
function stopJog() {
  if (jogDir === 0 && !jogTimer) return;
  jogDir = 0;
  document.getElementById('btnE').classList.remove('active');
  document.getElementById('btnQ').classList.remove('active');
  if (jogTimer) { clearInterval(jogTimer); jogTimer = null; }
  sendJog(0);
}
function estop() {
  stopKey(null); stopJog();
  fetch('/api/stop', {method:'POST'}).catch(()=>{});
}
function camGo(pct) {
  fetch('/api/cam', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({target: pct})}).catch(()=>{});
}
function toggleYolo() {
  yoloEnabled = !yoloEnabled;
  fetch('/api/yolo', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({enabled: yoloEnabled})}).catch(()=>{});
}
function setConf(v) {
  document.getElementById('confVal').textContent = Number(v).toFixed(2);
  fetch('/api/yolo', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({conf: Number(v)})}).catch(()=>{});
}
let recActive = false;
function toggleRec() {
  const action = recActive ? 'stop' : 'start';
  const tag = document.getElementById('recTag').value;
  const interval = Number(document.getElementById('recInterval').value);
  fetch('/api/rec', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({action, tag, interval})})
    .then(r=>r.json()).then(d=>{ if (d.msg) document.getElementById('recInfo').textContent = d.msg; }).catch(()=>{});
}
function capture() {
  const tag = document.getElementById('recTag').value;
  fetch('/api/capture', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({tag})})
    .then(r=>r.json()).then(d=>{ document.getElementById('recInfo').textContent = d.ok ? ('저장: ' + d.file) : ('실패: ' + d.error); }).catch(()=>{});
}

window.addEventListener('keydown', e => {
  if (e.target && ['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;
  const k = e.key.toLowerCase();
  if (k === ' ') { e.preventDefault(); estop(); return; }
  if (['w','a','s','d'].includes(k)) { e.preventDefault(); startKey(k); return; }
  if (k === 'e') { e.preventDefault(); startJog(1); return; }
  if (k === 'q') { e.preventDefault(); startJog(-1); return; }
  if (k === 'r') { e.preventDefault(); toggleRec(); return; }
  if (k === 'y') { e.preventDefault(); toggleYolo(); return; }
  if (k === '1') setSpeed(300); else if (k === '2') setSpeed(500);
  else if (k === '3') setSpeed(700); else if (k === '4') setSpeed(900);
  else if (k === 'c') capture();
});
window.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (['w','a','s','d'].includes(k)) stopKey(k);
  if (k === 'e' || k === 'q') stopJog();
});
window.addEventListener('blur', () => { stopKey(null); stopJog(); });

const ov = document.getElementById('ov');
const octx = ov.getContext('2d');
function drawDetections(boxes) {
  octx.clearRect(0, 0, ov.width, ov.height);
  if (!boxes || boxes.length === 0) return;
  boxes.forEach(b => {
    const [x1, y1, x2, y2] = b.bbox;
    const px = x1 * ov.width, py = y1 * ov.height;
    const pw = (x2 - x1) * ov.width, ph = (y2 - y1) * ov.height;
    const col = CLS_COL[b.cls] || '#facc15';
    octx.strokeStyle = col;
    octx.lineWidth = 3;
    octx.strokeRect(px, py, pw, ph);
    octx.fillStyle = col + '26';
    octx.fillRect(px, py, pw, ph);
    const lbl = `${b.name} ${(b.conf * 100).toFixed(0)}%`;
    octx.font = 'bold 15px Consolas, sans-serif';
    const tw = octx.measureText(lbl).width + 10;
    const ly = py >= 22 ? py - 22 : py + 2;
    octx.fillStyle = col;
    octx.fillRect(px, ly, tw, 20);
    octx.fillStyle = '#000';
    octx.fillText(lbl, px + 5, ly + 15);
  });
}

setInterval(() => {
  fetch('/api/status').then(r=>r.json()).then(d => {
    const t = d.telem || {};
    const y = d.yolo || {};
    document.getElementById('driveBadge').textContent = d.moving ? `주행 (${d.cmd_l}/${d.cmd_r})` : '정지';

    // ToF HUD
    let tofTxt = '-', hudTxt = 'ToF: -', hudCls = 'hud-tof';
    if (!t.tof_ok) { tofTxt = '미연결'; hudTxt = 'ToF: 미연결'; }
    else if (t.tof_mm !== null && t.tof_mm !== undefined) {
      const cm = (t.tof_mm / 10).toFixed(1);
      const stNote = (t.tof_status === 0 || t.tof_status === null) ? '' : ` (st=${t.tof_status})`;
      tofTxt = `${t.tof_mm} mm (${cm} cm)${stNote}`;
      hudTxt = `전방 ToF: ${t.tof_mm} mm (${cm} cm)${stNote}`;
      if (t.tof_status === 0) {
        if (t.tof_mm < 150) hudCls = 'hud-tof danger';
        else if (t.tof_mm < 300) hudCls = 'hud-tof warn';
      }
    }
    const hud = document.getElementById('hudTof');
    if (hud) { hud.textContent = hudTxt; hud.className = hudCls; }

    // YOLO Overlay + HUD
    yoloEnabled = !!y.enabled;
    const btnY = document.getElementById('btnYolo');
    if (btnY) { btnY.textContent = yoloEnabled ? 'Y: YOLO ON' : 'Y: YOLO OFF'; btnY.classList.toggle('active', yoloEnabled); }
    drawDetections(yoloEnabled ? y.boxes : []);
    const hy = document.getElementById('hudYolo');
    if (hy) {
      if (!y.ready) {
        hy.className = 'hud-yolo';
        hy.textContent = y.err ? ('YOLO 오류: ' + y.err) : 'YOLO 모델 로딩 중...';
      } else if (!y.enabled) {
        hy.className = 'hud-yolo';
        hy.textContent = `YOLO OFF (${y.backend})`;
      } else {
        const cnts = {};
        (y.boxes || []).forEach(b => { cnts[b.name] = (cnts[b.name] || 0) + 1; });
        const summary = Object.entries(cnts).map(([k,v]) => `${k}:${v}`).join(' ');
        hy.className = (y.boxes && y.boxes.length > 0) ? 'hud-yolo alert' : 'hud-yolo';
        hy.textContent = (y.boxes && y.boxes.length > 0)
          ? `[결함 검출!] ${summary} | ${y.infer_ms}ms (${y.fps} FPS, ${y.backend})`
          : `정상 (검출 없음) | ${y.infer_ms}ms (${y.fps} FPS, ${y.backend})`;
      }
    }

    // REC HUD
    const rc = d.rec || {};
    recActive = !!rc.active;
    const hudRec = document.getElementById('hudRec');
    const btnRec = document.getElementById('btnRec');
    if (hudRec) { hudRec.classList.toggle('on', recActive); if (recActive) hudRec.textContent = `● REC [${rc.tag}] ${rc.count}장`; }
    if (btnRec) { btnRec.classList.toggle('rec-on', recActive); btnRec.textContent = recActive ? `정지(${rc.count})` : 'R: 촬영'; }

    const tempColor = (d.pi_temp >= 78) ? '#f87171' : (d.pi_temp >= 70 ? '#fbbf24' : '#4ade80');
    const piTxt = `<span style="color:${tempColor}">${d.pi_temp !== null ? d.pi_temp + '°C' : '-'}</span> | ${d.pi_5v !== null ? d.pi_5v.toFixed(2) + 'V' : '-'}`;
    document.getElementById('stat').innerHTML =
      `제어 계층 : <b>${t.hw_backend || 'C'}</b><br>` +
      `Pi 5 상태 : <b>${piTxt}</b><br>` +
      `모터 L/R  : ${t.v1}V(${t.t1}°C) / ${t.v2}V(${t.t2}°C)<br>` +
      `전방 ToF  : <b>${tofTxt}</b><br>` +
      `캠 열림률 : L=${d.pos_L}% / R=${d.pos_R}% (${d.cam_msg})<br>` +
      `IMU Roll  : ${t.roll !== null ? t.roll + '°' : '-'} | 프레임: ${d.cam_frames}`;
  }).catch(()=>{});
}, 180);
</script>
</body>
</html>
"""


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
    cam = CameraStreamer(width=800, height=600, fps=15)
    ipc = CIpcPublisher()
    robot = RobotController()
    detector = YoloDetector(cam, ipc)
    robot.detector_ref = detector
    recorder = DataRecorder(cam, robot)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, obj, code=200):
            data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                data = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/api/status":
                st = robot.status_dict(cam)
                st["rec"] = recorder.status_dict()
                st["yolo"] = detector.status_dict()
                self._json(st)
            elif path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                last_cnt = -1
                try:
                    while True:
                        jpg, last_cnt = cam.wait_next_frame(last_cnt, timeout=2.0)
                        if jpg is None:
                            continue
                        self.wfile.write(
                            b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"
                        )
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            path = self.path.split("?")[0]
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8")) if body else {}
            except Exception:
                data = {}

            if path == "/api/drive":
                robot.drive(data.get("l", 0), data.get("r", 0))
                self._json({"ok": True})
            elif path == "/api/stop":
                robot.emergency_stop()
                self._json({"ok": True})
            elif path == "/api/cam":
                ok, msg = robot.cam_move_async(data.get("target", 0))
                self._json({"ok": ok, "msg": msg})
            elif path == "/api/cam_jog":
                ok, msg = robot.cam_jog(data.get("dir", 0))
                self._json({"ok": ok, "msg": msg})
            elif path == "/api/yolo":
                detector.set_config(enabled=data.get("enabled"), conf=data.get("conf"))
                self._json({"ok": True, "yolo": detector.status_dict()})
            elif path == "/api/rec":
                act = str(data.get("action", "toggle")).lower()
                if act == "start" or (act == "toggle" and not recorder.active):
                    ok, msg = recorder.start(data.get("tag", "normal"), data.get("interval", 0.5))
                else:
                    ok, msg = recorder.stop()
                self._json({"ok": ok, "msg": msg, "rec": recorder.status_dict()})
            elif path == "/api/capture":
                jpg, _ = cam.get_frame()
                if not jpg:
                    self._json({"ok": False, "error": "카메라 프레임 대기 중"}, 503)
                    return
                tag = DataRecorder._clean_tag(data.get("tag", "single"))
                CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
                fname = CAPTURE_DIR / f"{tag}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
                fname.write_bytes(jpg)
                self._json({"ok": True, "file": fname.name})
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)

    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    print(f"Web teleop (C HW + YOLO) ready on http://0.0.0.0:{port}", flush=True)
    try:
        server.serve_forever()
    finally:
        recorder.stop()
        detector.stop()
        server.server_close()
        robot.close()
        cam.stop()


if __name__ == "__main__":
    main()
