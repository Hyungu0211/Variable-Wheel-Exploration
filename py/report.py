"""Summarise the controller CSV logs written when PIPE_LOG_DIR is set.

Prints the measured control period (target 20 ms), for each stop reason the time from
the confirming camera frame to the zero command sent to the motors, and how many times each
defect class slowed the robot down (deposit and rust only slow it; they never stop it).
"""
import argparse
import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

KINDS = ("clear", "crack", "deposit", "foreign", "rust")  # same order as c/ipc.h


def pct(values, p):
    values = sorted(values)
    k = max(0, min(len(values) - 1, round(p / 100 * (len(values) - 1))))
    return values[k]


def describe(name, values, unit="ms"):
    if not values:
        print(f"{name}: no data")
        return
    print(f"{name}: n={len(values)} mean={statistics.fmean(values):.1f}{unit} "
          f"p50={pct(values, 50):.0f} p95={pct(values, 95):.0f} p99={pct(values, 99):.0f} "
          f"max={max(values):.0f}{unit}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logdir", type=Path)
    p.add_argument("--target", type=float, default=20.0, help="control period target, ms")
    args = p.parse_args()
    control, stops = args.logdir / "control.csv", args.logdir / "stops.csv"
    if not control.is_file() or not stops.is_file():
        sys.exit(f"control.csv / stops.csv not found in {args.logdir}")

    with control.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    periods = [int(r["period_ms"]) for r in rows if int(r["period_ms"]) > 0]
    describe("control period", periods)
    if periods:
        late = sum(v > args.target * 1.25 for v in periods)
        print(f"  periods over {args.target * 1.25:.0f} ms: {late} ({100 * late / len(periods):.1f}%)")
    ages = [int(r["ai_age_ms"]) for r in rows if int(r["ai_age_ms"]) >= 0]
    describe("AI result age seen by control", ages)

    episodes, prev = defaultdict(int), None
    for r in rows:
        slow = r["reason"] in ("SLOW", "PASS")
        kind = int(r["ai_kind"]) if slow else None
        if slow and kind != prev:
            episodes[KINDS[kind] if 0 <= kind < len(KINDS) else str(kind)] += 1
        prev = kind
    if episodes:
        print("slow-downs by defect: " + ", ".join(f"{k} {v}" for k, v in sorted(episodes.items())))
    else:
        print("slow-downs by defect: none")

    by_reason = defaultdict(list)
    with stops.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            lag = int(r["capture_to_stop_ms"])
            by_reason[r["reason"]].append(lag)
    if not by_reason:
        print("stops: none recorded")
    for reason, lags in sorted(by_reason.items()):
        if reason in ("CRACK", "BLOCKAGE"):
            describe(f"stop {reason} (confirming frame -> zero command)", [v for v in lags if v >= 0])
        else:
            print(f"stop {reason}: {len(lags)} times")


if __name__ == "__main__":
    main()
