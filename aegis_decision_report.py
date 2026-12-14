#!/usr/bin/env python3
"""
Summarize a Luna autopilot run from luna_decisions.jsonl (AEGIS_DECISION_LOG_V1).

Usage:
    python3 aegis_decision_report.py                      # latest trip that has a log
    python3 aegis_decision_report.py stream/static/trips/20261215_101500
    python3 aegis_decision_report.py path/to/luna_decisions.jsonl
    python3 aegis_decision_report.py --timeline           # also print every decision

Reads the log only; never touches the rover.
"""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent
TRIPS = ROOT / "stream" / "static" / "trips"
LOG_NAME = "luna_decisions.jsonl"


def find_log(arg):
    if arg:
        p = Path(arg).expanduser()
        if p.is_dir():
            p = p / LOG_NAME
        if not p.is_file():
            sys.exit(f"No {LOG_NAME} at {p}")
        return p
    logs = sorted(TRIPS.glob(f"*/{LOG_NAME}"), key=lambda q: q.stat().st_mtime)
    if not logs:
        sys.exit(f"No {LOG_NAME} found under {TRIPS}")
    return logs[-1]


def load(path):
    out = []
    for i, line in enumerate(path.read_text().splitlines(), 1):
        try:
            out.append(json.loads(line))
        except ValueError:
            print(f"(skipping bad line {i})")
    return out


def short(text, n=110):
    text = " ".join(str(text or "").split())
    return text if len(text) <= n else text[: n - 1] + "…"


def describe_call(ev):
    a = ev.get("args") or {}
    tool = ev.get("tool")
    if tool == "move_rover":
        if a.get("op") == "TURN":
            return f"TURN {a.get('turn_dir')} {a.get('turn_degrees')}°"
        d = a.get("distance_m", a.get("move_duration_s"))
        unit = "m" if "distance_m" in a else "s"
        sign = "REV " if (a.get("spd") or 1) < 0 else ""
        return f"MOVE {sign}{d}{unit}"
    if tool == "no_op":
        return "no_op"
    return tool


def report(events, timeline=False):
    calls = [e for e in events if e["event"] == "tool_call"]
    results = {e.get("call_id"): e for e in events if e["event"] == "result"}
    cycles = [e for e in events if e["event"] == "cycle"]

    print(f"Cycles: {len(cycles)}   Luna tool calls: {len(calls)}")
    if events:
        print(f"Time: {events[0]['t']} → {events[-1]['t']}")

    tc = Counter(describe_call(c).split()[0] for c in calls)
    print("Tools chosen: " + ", ".join(f"{k} {v}" for k, v in tc.most_common()))
    ec = Counter(e["event"] for e in events)
    print(f"Scans done {ec['scan_done']}, refused {ec['scan_refused']}, postponed "
          f"{ec['scan_postponed']} | no-op reconsiders {ec['no_op_reconsider']} | "
          f"idle holds {ec['idle_hold']}")

    # Movement outcomes
    moves = [r for r in results.values() if (r.get("command") or {}).get("op") == "MOVE"]
    turns = [r for r in results.values() if (r.get("command") or {}).get("op") == "TURN"]
    if moves:
        st = Counter(r.get("status") for r in moves)
        planned = sum((r["command"].get("planned_distance_m") or 0) for r in moves
                      if r.get("status") in ("completed", "partial"))
        print(f"\nMOVES: {len(moves)} ({', '.join(f'{k} {v}' for k, v in st.items())}); "
              f"planned distance driven about {planned:.2f} m")
        why = Counter((r.get("stopped_by") or {}).get("reason") for r in moves if r.get("stopped_by"))
        for reason, n in why.most_common():
            print(f"   stopped {n}x: {reason}")
    if turns:
        errs = []
        for r in turns:
            req = r["command"].get("turn_degrees")
            act = r.get("actual_turn_degrees")
            if isinstance(req, (int, float)) and isinstance(act, (int, float)):
                errs.append(abs(act) - req)
        st = Counter(r.get("status") for r in turns)
        line = f"TURNS: {len(turns)} ({', '.join(f'{k} {v}' for k, v in st.items())})"
        if errs:
            line += (f"; overshoot mean {sum(errs) / len(errs):+.1f}°, "
                     f"worst {max(errs, key=abs):+.1f}°")
        print(line)

    noops = [c for c in calls if c.get("tool") == "no_op"]
    if noops:
        print(f"\nNO-OP reasons ({len(noops)}):")
        for c in noops[-8:]:
            print(f"   c{c['cycle']}: {short((c.get('args') or {}).get('reason') or c.get('luna_text'))}")

    # Simple health verdict
    print("\nVerdict:")
    # Distinct cycles: one cycle can hold several move_rover calls, which
    # made this read "12 of 11 cycles" before.
    acted = len({c.get("cycle") for c in calls if c.get("tool") == "move_rover"})
    if not calls:
        print("   Luna never answered with a tool call.")
    elif acted == 0:
        print("   The rover never moved: check the no-op reasons above.")
    else:
        share = acted / max(1, len(cycles))
        print(f"   Moved or turned in {acted} of {len(cycles)} cycles ({share:.0%}).")
        if ec["idle_hold"]:
            print("   It hit the idle hold at least once (8 still cycles in a row).")

    if timeline:
        print("\nTimeline:")
        for e in events:
            if e["event"] == "cycle":
                s = e.get("since_last_scan") or {}
                print(f" c{e['cycle']:<3} pose={e.get('pose')} travel_left={s.get('estimated_travel_left_m')} "
                      f"facing={s.get('now_facing_scan_direction')} nudge={e.get('idle_nudge')}")
            elif e["event"] == "tool_call":
                print(f"      → {describe_call(e):<18} {short(e.get('luna_text'), 90)}")
            elif e["event"] == "result":
                sb = (e.get("stopped_by") or {}).get("reason") or e.get("reason") or ""
                print(f"        = {e.get('status')} {sb}")
            elif e["event"] not in ("cycle",):
                print(f"      · {e['event']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", nargs="?", help="trip folder or luna_decisions.jsonl (default: latest)")
    ap.add_argument("--timeline", action="store_true", help="print every decision in order")
    args = ap.parse_args()
    path = find_log(args.path)
    print(f"Log: {path}\n")
    report(load(path), args.timeline)


if __name__ == "__main__":
    main()
