#!/usr/bin/env python3
"""
AEGIS forward-speed calibration (AEGIS_MOTION_CALIBRATION_V1).

Drives the rover STRAIGHT FORWARD for a fixed time at several speed factors.
After each run you tape-measure how far it went (start mark to stop mark,
same point on the rover) and type the distance in. The result is saved to
utils/rover_motion_calibration.json, which the autopilot, Luna's prompt and
the NavigationMap all read at startup.

THE ROVER WILL MOVE. Run it on the floor with at least 3 m of clear space
ahead. Do NOT run it while aegis.py is running (both use the Mega serial port).
Ctrl+C at any time sends STOP.

Usage (on the Pi, from ~/aegis):
    python3 aegis_speed_calibration.py                    # 0.3, 0.5, 0.7 for 2 s each
    python3 aegis_speed_calibration.py --speeds 0.2 0.3 0.5 0.7 --seconds 3
    python3 aegis_speed_calibration.py --dry-run          # no serial, shows bytes only
"""

import argparse
import json
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT_FILE = ROOT / "utils" / "rover_motion_calibration.json"

STOP = b"\x00"
CMD_PERIOD_S = 0.1          # same cadence as execute_supervised_movement
MIN_FRONT_CLEAR_CM = 60.0   # refuse to start if a VALID front ultrasonic is closer


def move_byte(spd):
    """Same encoding as rover/UART.py generate_command('MOVE', spd)."""
    spd = max(-1.0, min(1.0, float(spd)))
    bits = int(abs(spd) * 63)
    return bytes([((spd < 0 and bits > 0) << 6) | bits])


class Telemetry:
    """Reads Mega telemetry lines in the background (rpm + ultrasonics)."""

    KEYS = ("LFR", "LMR", "LRR", "RFR", "RMR", "RRR", "USLF", "USCT", "USRT")

    def __init__(self, ser):
        self.ser = ser
        self.latest = {}
        self.rpm_samples = []
        self.recording = False
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop:
            try:
                line = self.ser.readline().decode("utf-8", "replace")
            except Exception:
                time.sleep(0.05)
                continue
            vals = dict(re.findall(r"([A-Z]+)=(-?[\d.]+)", line))
            got = {k: float(vals[k]) for k in self.KEYS if k in vals}
            if not got:
                continue
            self.latest = got
            if self.recording:
                rpms = [abs(got[k]) for k in ("LFR", "LMR", "LRR", "RFR", "RMR", "RRR") if k in got]
                if rpms:
                    self.rpm_samples.append(sum(rpms) / len(rpms))

    def close(self):
        self._stop = True


def valid_cm(v):
    return v is not None and 2.0 <= v <= 400.0


def drive(ser, spd, seconds, tel):
    cmd = move_byte(spd)
    if tel:
        tel.rpm_samples.clear()
        tel.recording = True
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < seconds:
            if ser:
                ser.write(cmd)
            time.sleep(CMD_PERIOD_S)
    finally:
        if ser:
            ser.write(STOP)          # then silence: the Mega timeout also stops
        if tel:
            tel.recording = False
    return time.monotonic() - t0


def ask_distance_cm(prompt):
    while True:
        raw = input(prompt).strip().lower()
        if raw in ("", "s", "skip"):
            return None
        if raw in ("q", "quit"):
            raise KeyboardInterrupt
        try:
            v = float(raw)
            if v >= 0:
                return v
        except ValueError:
            pass
        print("   Enter a number of centimetres, blank to skip, or q to quit.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.3, 0.5, 0.7])
    ap.add_argument("--seconds", type=float, default=2.0, help="drive time per run (default 2)")
    ap.add_argument("--repeats", type=int, default=1, help="runs per speed (averaged)")
    ap.add_argument("--cruise", type=float, default=0.5, help="speed factor the autopilot will use")
    ap.add_argument("--port", default="/dev/ttyAMA2")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true", help="no serial port; print bytes only")
    args = ap.parse_args()

    for s in args.speeds:
        if not 0 < s <= 1:
            sys.exit(f"speed {s} must be in (0, 1]; this script only drives forward")
    if not 0.5 <= args.seconds <= 5:
        sys.exit("--seconds must be between 0.5 and 5")

    ser = tel = None
    if not args.dry_run:
        try:
            from serial import Serial
        except ImportError:
            sys.exit("pyserial not installed")
        try:
            ser = Serial(args.port, args.baud, timeout=0.2, exclusive=True)
        except Exception as e:
            sys.exit(f"Cannot open {args.port}: {e}\nIs aegis.py still running?")
        time.sleep(0.5)
        ser.write(STOP)
        tel = Telemetry(ser)
        time.sleep(1.0)

    print("\nAEGIS speed calibration. THE ROVER WILL DRIVE FORWARD.")
    print(f"Each run: {args.seconds:.1f} s straight ahead. Need about 3 m of clear floor.")
    print("Before each run, mark the floor at a fixed point on the rover (e.g. the front-left wheel hub).\n")

    runs = []
    try:
        for spd in args.speeds:
            for rep in range(args.repeats):
                label = f"spd {spd:.2f}" + (f" run {rep + 1}/{args.repeats}" if args.repeats > 1 else "")
                cmd = input(f"[{label}] Mark the start, then press Enter to drive (s = skip, q = quit): ").strip().lower()
                if cmd in ("q", "quit"):
                    raise KeyboardInterrupt
                if cmd in ("s", "skip"):
                    continue

                if tel:
                    front = [tel.latest.get(k) for k in ("USLF", "USCT", "USRT")]
                    close = [v for v in front if valid_cm(v) and v < MIN_FRONT_CLEAR_CM]
                    if close:
                        print(f"   Refusing: a front ultrasonic reads {min(close):.0f} cm. Clear the path.")
                        continue

                for n in (3, 2, 1):
                    print(f"   {n}...", end=" ", flush=True)
                    time.sleep(0.7)
                print("GO")
                if args.dry_run:
                    print(f"   (dry run) would send {move_byte(spd).hex()} every {CMD_PERIOD_S}s, then 00")
                actual_s = drive(ser, spd, args.seconds, tel)
                time.sleep(1.0)   # let it coast to a stop before measuring

                rpm = (sum(tel.rpm_samples) / len(tel.rpm_samples)) if tel and tel.rpm_samples else None
                print(f"   drove {actual_s:.2f} s" + (f", mean wheel rpm {rpm:.1f}" if rpm else ""))
                d_cm = ask_distance_cm("   Measured distance in cm (blank = skip): ")
                if d_cm is None:
                    continue
                mps = d_cm / 100.0 / actual_s
                print(f"   -> {mps:.3f} m/s")
                runs.append({"spd": spd, "seconds": round(actual_s, 3), "distance_cm": d_cm,
                             "m_per_s": round(mps, 4), "mean_wheel_rpm": round(rpm, 1) if rpm else None})
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        if ser:
            ser.write(STOP)
            time.sleep(0.2)
            tel.close()
            ser.close()

    if not runs:
        print("No measured runs; nothing saved.")
        return

    table = {}
    for spd in sorted({r["spd"] for r in runs}):
        vals = [r["m_per_s"] for r in runs if r["spd"] == spd]
        table[f"{spd:g}"] = round(sum(vals) / len(vals), 4)

    print("\nResult (m/s by speed factor):")
    for k, v in table.items():
        print(f"   spd {k:>4}: {v:.3f} m/s")

    slow = [k for k, v in table.items() if v < 0.05]
    if slow:
        print(f"   WARNING: spd {', '.join(slow)} barely moved (motor dead band).")

    cruise = args.cruise
    if f"{cruise:g}" not in table:
        print(f"   Note: cruise speed {cruise} was not measured; it will be interpolated.")

    if args.dry_run:
        print("(dry run: not saved)")
        return
    if input(f"\nSave to {OUT_FILE.relative_to(ROOT)} with cruise spd {cruise}? [y/N] ").strip().lower() != "y":
        print("Not saved.")
        return

    OUT_FILE.write_text(json.dumps({
        "measured_at": datetime.now().isoformat(timespec="seconds"),
        "seconds_per_run": args.seconds,
        "cruise_spd": cruise,
        "m_per_s_by_spd": table,
        "runs": runs,
        "note": "Timed-run distance / time, so start-up and coast are included, "
                "the same way an autopilot timed MOVE behaves.",
    }, indent=2) + "\n")
    print(f"Saved. Restart aegis.py to use it.")


if __name__ == "__main__":
    main()
