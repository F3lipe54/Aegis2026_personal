#!/usr/bin/env python3
"""
AEGIS Luna replay (AEGIS_LUNA_REPLAY_V1): run the REAL Luna model on LiDAR
scans saved by earlier trips, with the CURRENT prompt and code, motors off.

For each trip:
  1. Recompute the corridor numbers from the saved cloud with the current
     (patched) rover/lidar_corridor.py.
  2. Redraw perception_layers.png with the current (fixed-front) renderer.
  3. Give Luna the scan exactly as autopilot.py does (the real vision call,
     then the LATEST COMPLETED LIDAR OBSERVATION message), plus the trip's
     camera photo and last telemetry.
  4. Ask Luna to decide. MOVE/TURN results are SIMULATED as completed and
     fed back, so you see whether she chains moves, turns and rescans.
     A rescan request ends the trip (no new scan exists offline).

Nothing is sent to the rover: no serial port, no motors, no LiDAR.
It DOES call the OpenAI API (about 1 vision call + a few decisions per trip).

Usage (from ~/aegis):
    python3 aegis_luna_replay.py --list
    python3 aegis_luna_replay.py                       # 4 most recent scans, 4 steps each
    python3 aegis_luna_replay.py --trips 20261124_185825 20261125_160911 --steps 6
    python3 aegis_luna_replay.py --count 8

Output: replay_runs/<time>/<trip>/luna_decisions.jsonl (+ map, perception)
and a summary per trip from aegis_decision_report.py.
"""

import argparse
import io
import json
import os
import shutil
import sys
import time
import types
import numpy as np
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parent
TRIPS = ROOT / "stream" / "static" / "trips"
OUT_ROOT = ROOT / "replay_runs"


def replayable_trips():
    """Trips with a scan package, a full-geometry NPZ and a cloud."""
    out = []
    for t in sorted(TRIPS.iterdir()):
        pkg = t / "lidar_package"
        npz = sorted(t.glob("perception_*/full_point_geometry.npz"))
        clouds = sorted(t.glob("cloud_*.txt"))
        if (pkg / "geometry_regions.json").is_file() and npz and clouds:
            out.append(t)
    return out


def trip_inputs(trip):
    # Newest scan file that loads (a power cut can leave the last one half written).
    npz = None
    for cand in sorted(trip.glob("perception_*/full_point_geometry.npz"), reverse=True):
        try:
            with np.load(cand, allow_pickle=False) as d:
                d["points_xyz_intensity"].shape
            npz = cand
            break
        except Exception:
            continue
    if npz is None:
        raise ValueError("no loadable full_point_geometry.npz")
    pkg = trip / "lidar_package"
    manifest = {}
    if (pkg / "package_manifest.json").is_file():
        manifest = json.loads((pkg / "package_manifest.json").read_text())
    cloud = Path(manifest.get("source_cloud") or sorted(trip.glob("cloud_*.txt"))[-1])
    views = {}
    for k, v in (manifest.get("views") or {}).items():
        p = Path(v)
        if not p.is_file():
            p = pkg / p.name
        if p.is_file():
            views[k] = str(p)
    cams = sorted(trip.glob("camera_*.jpg"))
    tels = sorted(trip.glob("tel_*.json"))
    return dict(npz=npz, pkg=pkg, cloud=cloud, views=views, manifest=manifest,
                camera=cams[-1] if cams else None, telemetry=tels[-1] if tels else None)


def last_telemetry(path):
    if path is None:
        return {}
    try:
        data = json.loads(path.read_text())
    except Exception:
        return {}
    if isinstance(data, list):
        data = data[-1] if data else {}
    if isinstance(data, dict):
        data = dict(data)
        data["_rx_monotonic_s"] = time.monotonic()
        return data
    return {}


def replay_trip(trip, out_dir, steps, model, quiet):
    import numpy as np
    from rover.autopilot import Autopilot
    from rover.lidar_corridor import assess_corridors
    from rover.aegis_lidar_scene import create_perception_outputs
    from utils import rover_motion as M

    out_dir.mkdir(parents=True, exist_ok=True)
    inp = trip_inputs(trip)
    tel = last_telemetry(inp["telemetry"])

    # Fresh corridor numbers and perception image from the saved cloud.
    regions = out_dir / "geometry_regions.json"           # copy: Luna's vision
    shutil.copy2(inp["pkg"] / "geometry_regions.json", regions)   # text is saved next to it
    corridor = assess_corridors(inp["cloud"], regions, npz_file=inp["npz"])
    pts = np.load(inp["npz"])["points_xyz_intensity"]
    buf = io.StringIO()
    with redirect_stdout(buf):
        saved = create_perception_outputs(pts, out_dir / "perception",
                                          source_name=trip.name, save_full_geometry=False)
    views = dict(inp["views"])
    if saved.get("perception_layers"):
        views["perception_layers"] = saved["perception_layers"]

    front = corridor["directions"]["front"]
    print(f"   corridor (current code): front travel "
          f"{front.get('provisional_travel_distance_after_margin_m')} m, nearest "
          f"{front.get('nearest_any_qualifying_return_m')} m | camera: "
          f"{'yes' if inp['camera'] else 'no'} | telemetry: {'yes' if tel else 'no'}")

    ap = Autopilot()
    if model:
        ap.model_name = model
    ap.update_navigation_state_from_telemetry(tel)

    evidence = {
        "summary_file": str(regions),
        "views": views,
        "source_cloud": str(inp["cloud"]),
        "full_geometry_file": str(inp["npz"]),
        "region_count": inp["manifest"].get("region_count"),
        "lidar_corridor_assessment": corridor,
    }
    print("   Luna is reading the eight LiDAR images...")
    t0 = time.time()
    ap.add_lidar_evidence(evidence)
    print(f"   ...done in {time.time() - t0:.1f} s")

    # Same state updates _handle_lidar_scan makes after a real scan.
    st = ap.navigation_state
    st["last_lidar_time"] = time.time()
    st["yaw_at_last_lidar_deg"] = st.get("current_yaw_deg")
    st["heading_change_since_lidar_deg"] = 0.0
    st["scans_since_motion"] = 1
    ap.scan_pose = (ap.navigation_map.x_m, ap.navigation_map.y_m, ap.navigation_map.heading_deg)
    ap.latest_scan_npz = str(inp["npz"])   # AEGIS_REUSE_SCAN_V1
    if inp["camera"]:
        ap.add_camera_observation(str(inp["camera"]), context="post_lidar", detail="high")

    # Offline: a new scan or a new photo cannot be taken.
    stop = {"why": None}

    class _RescanRequested(Exception):
        pass

    def no_rescan(call, scanner, ugv_cam, dump_folder, get_current_telemetry):
        # Offline there is no new scan: end this trip right here instead of
        # letting Luna keep deciding without the scan she asked for.
        stop["why"] = "Luna asked for a new scan (correct after using up the travel; needs the real rover)"
        ap._log("replay_rescan_requested", call_id=call.id)
        raise _RescanRequested()

    def no_camera(call, ugv_cam, dump_folder):
        ap.update_memory({"role": "tool", "tool_call_id": call.id, "content": json.dumps(
            {"status": "unavailable", "reason": "Offline replay: use the latest image in memory."})})

    ap._handle_lidar_scan = no_rescan
    ap._handle_camera_capture = no_camera
    sys.modules["rover.local_ai"] = types.SimpleNamespace(submit_shadow=lambda *a, **k: None)

    for step in range(1, steps + 1):
        buf = io.StringIO()
        actions = []
        with redirect_stdout(buf):
            try:
                actions = ap.decide_actions(tel, None, None, str(out_dir), lambda: tel)
            except _RescanRequested:
                pass
        if not quiet:
            for line in buf.getvalue().splitlines():
                if not line.startswith("[AI] GPT requested"):
                    print("      " + line[:300])
        if stop["why"]:
            print(f"   step {step}: {stop['why']}; trip ends.")
            break
        if not actions:
            print(f"   step {step}: no action (hold or nothing chosen)")
            continue

        call = actions[0]
        args = json.loads(call.function.arguments or "{}")
        sls = ap._since_last_scan() or {}
        if call.function.name == "no_op":
            print(f"   step {step}: no_op: {args.get('reason')}")
            ap.add_tool_result(call.id, {"status": "completed", "result": "Rover remained stationary"})
            continue

        if args.get("op") == "TURN":
            deg = args.get("turn_degrees", 15)
            deg = min(range(15, 151, 15), key=lambda x: abs(x - deg))
            args.update(turn_degrees=deg, spd=0.9)
            turn_res = {"command": args, "status": "completed",
                        "actual_turn_degrees": deg, "movement_duration_s": 1.0,
                        "simulated": True}
            if args.get("then_move"):
                # AEGIS_TURN_THEN_MOVE_V1, same as the executor.
                ap.add_tool_result(call.id, turn_res, send_to_memory=False)
                free = (ap._since_last_scan() or {}).get("estimated_travel_left_m")
                if isinstance(free, (int, float)) and free >= 0.25:
                    dist = min(free, M.MAX_MOVE_DISTANCE_M)
                    secs = M.duration_for_distance(dist)
                    margs = {"op": "MOVE", "spd": M.CRUISE_SPD, "distance_m": round(dist, 2),
                             "move_duration_s": round(secs, 2),
                             "planned_distance_m": round(secs * M.CRUISE_M_PER_S, 2)}
                    print(f"   step {step}: TURN {args.get('turn_dir')} {deg}° + THEN MOVE "
                          f"{margs['planned_distance_m']} m")
                    ap.add_tool_result(call.id, {"command": margs, "status": "completed",
                                                 "movement_duration_s": secs, "simulated": True,
                                                 "after_turn": turn_res})
                else:
                    print(f"   step {step}: TURN {args.get('turn_dir')} {deg}° (then_move skipped: {free} m)")
                    turn_res["then_move_skipped"] = f"free travel {free} m"
                    ap.add_tool_result(call.id, turn_res, record=False)
            else:
                print(f"   step {step}: TURN {args.get('turn_dir')} {deg}°")
                ap.add_tool_result(call.id, turn_res)
        else:
            dist = args.get("distance_m")
            direction = -1 if (args.get("spd") or 1) < 0 else 1
            secs = M.duration_for_distance(dist) if dist is not None else float(args.get("move_duration_s", 1.5))
            planned = round(secs * M.CRUISE_M_PER_S, 2)
            left = sls.get("estimated_travel_left_m")
            flag = ""
            if direction > 0 and isinstance(left, (int, float)) and planned > left + 0.05:
                flag = f"  !! asks {planned} m but only {left} m measured"
            print(f"   step {step}: MOVE {'REV ' if direction < 0 else ''}{planned} m "
                  f"(travel left was {left}){flag}")
            args.update(spd=direction * M.CRUISE_SPD, move_duration_s=round(secs, 2),
                        planned_distance_m=planned)
            ap.add_tool_result(call.id, {"command": args, "status": "completed",
                                         "movement_duration_s": secs, "simulated": True})


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--list", action="store_true", help="list replayable trips and exit")
    p.add_argument("--trips", nargs="+", help="trip folder names (default: most recent)")
    p.add_argument("--count", type=int, default=4, help="how many recent trips (default 4)")
    p.add_argument("--steps", type=int, default=4, help="decisions per trip (default 4)")
    p.add_argument("--model", help="override Luna's model name")
    p.add_argument("--quiet", action="store_true", help="hide autopilot console output")
    args = p.parse_args()

    trips = replayable_trips()
    if args.list:
        for t in trips:
            i = trip_inputs(t)
            print(f"{t.name}  camera={'yes' if i['camera'] else 'no '}  telemetry={'yes' if i['telemetry'] else 'no'}")
        print(f"{len(trips)} replayable trips")
        return

    if args.trips:
        by_name = {t.name: t for t in trips}
        missing = [n for n in args.trips if n not in by_name]
        if missing:
            sys.exit(f"Not replayable: {missing}. See --list.")
        chosen = [by_name[n] for n in args.trips]
    else:
        chosen = trips[-args.count:]

    if not os.getenv("OPENAI_API_KEY"):
        sys.exit("OPENAI_API_KEY is not set.")

    sys.path.insert(0, str(ROOT))
    os.environ.setdefault("MPLBACKEND", "Agg")
    run_dir = OUT_ROOT / time.strftime("%Y%m%d_%H%M%S")
    print(f"Replay of {len(chosen)} trips, {args.steps} decisions each. Motors are NOT used.")
    print(f"Output: {run_dir}\n")

    import aegis_decision_report as R

    for trip in chosen:
        print(f"=== {trip.name}")
        try:
            replay_trip(trip, run_dir / trip.name, args.steps, args.model, args.quiet)
        except Exception as e:
            print(f"   FAILED: {type(e).__name__}: {e}")
            continue
        log = run_dir / trip.name / R.LOG_NAME
        if log.is_file():
            print("   --- summary")
            buf = io.StringIO()
            with redirect_stdout(buf):
                R.report(R.load(log))
            for line in buf.getvalue().splitlines():
                print("   " + line)
        print()


if __name__ == "__main__":
    main()
