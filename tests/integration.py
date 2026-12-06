"""Exercise the compiled controller via its real UDP and IPC boundaries."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "py"))
from station import Link
from vision import Publisher, Detection
from threading import Event, Thread
import ctypes as C
import csv
import tempfile

exe = ROOT / "build" / ("robot.exe" if os.name == "nt" else "robot")
port = 43779
logdir = Path(tempfile.mkdtemp(prefix="pipebot_log_"))
env = dict(os.environ, PIPE_LOG_DIR=str(logdir), PIPE_ROLL_GAIN="1.0", PIPE_TRIM_MAX="20",
           PIPE_PASS_MS="1500")
bad = subprocess.run([str(exe), "--sim", "127.0.0.1", "127.0.0.1", str(port), "180", "450"],
                     env=dict(os.environ, PIPE_AI_CONF="1.5"), capture_output=True, timeout=5)
assert bad.returncode != 0, "PIPE_AI_CONF outside 0.05..0.95 must be refused"
print("PASS invalid PIPE_AI_CONF refused")
proc = subprocess.Popen([str(exe), "--sim", "127.0.0.1", "127.0.0.1", str(port), "180", "450"],
                        env=env)
link = Link("127.0.0.1", port)
pub = Publisher()
ai_stop = Event()
ai_kind = 0
ai_conf = .95
auto_ai = True


def produce():
    while not ai_stop.is_set():
        if auto_ai:
            pub.send(pub.lib.ipc_clock_ms(), ai_kind, ai_conf if ai_kind else 0)
        ai_stop.wait(.08)


def expect(test, msg, timeout=2.6):
    last = None
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        last = link.send()
        if test(last):
            print("PASS", msg, flush=True)
            return
        time.sleep(.035)
    raise AssertionError((msg, last))


def rearm():
    expect(lambda s: s["reason"] == "DISARMED", "clear alone does not restart")
    time.sleep(.26)
    link.send("ARM")
    expect(lambda s: s["armed"], "explicit neutral rearm")


worker = Thread(target=produce, daemon=True)
try:
    time.sleep(.4)
    assert proc.poll() is None
    link.send("STOP")
    worker.start()
    rearm()
    link.send("DRIVE", 60)
    expect(lambda s: s["speed"] == 60, "drive")
    link.send("LIGHT", 60)
    expect(lambda s: s["light"] == 60 and s["light_ok"] and s["speed"] == 60,
           "LED level applied without touching drive")
    link.send("SIMROLL", 10)
    expect(lambda s: s["roll_deg"] == 10 and s["trim"] == 10 and s["speed"] == 60,
           "roll correction trims left/right")
    link.send("SIMROLL", 1)
    expect(lambda s: s["trim"] == 0, "roll inside deadband ignored")
    link.send("SIMROLL", 40)
    expect(lambda s: s["trim"] == 20, "roll trim limited")
    link.send("SIMROLL", 0)
    expect(lambda s: s["trim"] == 0 and s["loop_ms"] > 0 and s["ai_age_ms"] >= 0,
           "status reports loop period and AI age")
    auto_ai = False
    time.sleep(.10)
    stamp=pub.lib.ipc_clock_ms()
    assert pub.send(stamp,3,.92)
    expect(lambda s:s["reason"]=="SLOW" and s["speed"]==30, "first distinct detection slows")
    for _ in range(5):
        time.sleep(.035)
        assert link.send()["armed"], "one frame counted twice"
    assert pub.send(pub.lib.ipc_clock_ms(),3,.92)
    expect(lambda s: s["reason"]=="BLOCKAGE" and s["speed"]==0, "second foreign frame stops")
    auto_ai=True
    rearm()
    link.send("DRIVE", -30)
    expect(lambda s:s["speed"]==-30,"reverse")
    ai_kind=1
    expect(lambda s:s["reason"]=="CRACK" and s["speed"]==0,"crack stop")
    time.sleep(.26)
    link.send("ARM")
    time.sleep(.3)
    assert not link.send()["armed"], "ARM must be refused while a crack is in view"
    print("PASS arm refused while crack is visible")
    link.send("PASS")
    expect(lambda s:s["armed"],"PASS re-arms with the crack in view")
    link.send("DRIVE",40)
    expect(lambda s:s["reason"]=="PASS" and s["speed"]==20,"crack passed at half output")
    expect(lambda s:s["reason"]=="CRACK" and s["speed"]==0,
           "stops again when the PASS window ends with the crack still in view",timeout=3.5)
    ai_kind=0
    rearm()
    link.send("DRIVE",40)
    expect(lambda s:s["speed"]==40,"drive before slow-only defects")
    ai_conf,ai_kind=.30,1  # below the default PIPE_AI_CONF 0.35: treated as clear
    for _ in range(8):
        time.sleep(.05)
        state=link.send()
        assert state["armed"] and state["speed"]==40 and state["reason"]=="DRIVE",state
    print("PASS detection below PIPE_AI_CONF is ignored")
    ai_conf,ai_kind=.40,0
    for kind,name in ((4,"rust"),(2,"deposit")):
        ai_kind=kind
        expect(lambda s:s["reason"]=="SLOW" and s["speed"]==20 and s["defect"]==name,f"{name} slows")
        for _ in range(12):  # ~0.6 s of frames, heartbeat kept under the 500 ms timeout
            time.sleep(.05)
            state=link.send()
            assert state["armed"] and state["reason"]=="SLOW" and state["speed"]==20,state
        print("PASS",name,"never stops")
    link.send("STOP")
    rearm()  # ARM is accepted while only a slow-only defect (deposit) is in view
    ai_kind=0
    link.send("DRIVE",40)
    expect(lambda s:s["speed"]==40,"drive before wheel adjustment")
    link.send("WHEEL",250)
    expect(lambda s:s["reason"]=="WAIT_STOP" and s["wheel"]==0,"wheel waits for stationary feedback")
    expect(lambda s:s["wheel_phase"]=="HOME" and s["speed"]==0,"servos contract to the end first")
    expect(lambda s:s["wheel_phase"]=="EXPAND" and s["wheel"]==0,"then expand by measured time")
    expect(lambda s:s["wheel"]==250 and s["speed"]==0,"stopped wheel preset applied")
    link.send("DRIVE",40)
    expect(lambda s:s["reason"]=="ADJUSTING" and s["speed"]==0,"drive inhibited during wheel travel")
    expect(lambda s:s["speed"]==40,"drive after servo settling")
    link.send("WHEEL",200)
    expect(lambda s:s["wheel_phase"]=="HOME","second adjustment starts")
    link.send("STOP")
    expect(lambda s:s["wheel_phase"]=="IDLE" and s["wheel"]==0 and not s["armed"],
           "STOP aborts servo travel and marks diameter unknown")
    rearm()
    link.send("DRIVE",40)
    expect(lambda s:s["speed"]==40,"drive again after abort")
    link.send("SIMDIST",100)
    expect(lambda s:s["reason"]=="OBSTACLE" and not s["armed"] and s["speed"]==0,"ToF stop")
    link.send("SIMDIST",1000)
    rearm()
    link.send("DRIVE",30)
    expect(lambda s:s["speed"]==30,"drive before timeout")
    time.sleep(.72)
    state=link.send()
    assert not state["armed"] and state["speed"]==0 and state["reason"]=="CMD_TIMEOUT",state
    print("PASS command loss stops")
    rearm()
    auto_ai=False
    expect(lambda s:s["reason"]=="AI_STALE" and not s["armed"],"AI publisher loss stops")
    auto_ai=True
    rearm()
    # Verify the separate user-facing simulator can publish while our producer is stopped.
    auto_ai=False
    time.sleep(.12)
    demo=subprocess.Popen([sys.executable,str(ROOT/"py"/"vision.py"),"--scene","foreign","--fps","8"])
    try:
        expect(lambda s:s["reason"]=="BLOCKAGE" and not s["armed"],"standalone Python AI -> C IPC")
    finally:
        demo.terminate()
        demo.wait(timeout=5)
finally:
    ai_stop.set()
    if worker.is_alive(): worker.join(2)
    link.sock.close()
    if os.name=="nt": proc.terminate()
    else: proc.send_signal(signal.SIGTERM)
    proc.wait(timeout=5)

with (logdir / "control.csv").open(newline="") as f:
    control_rows = list(csv.DictReader(f))
with (logdir / "stops.csv").open(newline="") as f:
    stop_rows = list(csv.DictReader(f))
assert len(control_rows) > 100, len(control_rows)
lags = {r["reason"]: int(r["capture_to_stop_ms"]) for r in stop_rows}
assert lags.get("CRACK", -1) >= 0 and lags.get("BLOCKAGE", -1) >= 0, stop_rows
print("PASS measurement logs written", f"(CRACK {lags['CRACK']} ms, BLOCKAGE {lags['BLOCKAGE']} ms)")
subprocess.run([sys.executable, str(ROOT / "py" / "report.py"), str(logdir)], check=True)
