"""
AEGIS_MOTION_CALIBRATION_V1

One place for how fast the rover actually drives. Used by:
  - rover/UART.py        autopilot MOVE executor (distance -> seconds)
  - rover/autopilot.py   Luna's prompt and tool descriptions
  - rover/navigation_map.py  dead-reckoning pose

Values come from utils/rover_motion_calibration.json, which
aegis_speed_calibration.py writes after a tape-measure run. Until that
file exists, the PROVISIONAL numbers below are used.
"""

import json
from pathlib import Path

CALIBRATION_FILE = Path(__file__).with_name("rover_motion_calibration.json")

# Autopilot forward/reverse MOVE always uses this speed factor.
# Luna picks the distance and direction, not the speed, because low
# speeds (0.2 in the Nov 24 logs) are near the motor dead band.
CRUISE_SPD = 0.5

# Provisional: metres per second at each speed factor.
# 0.396 m/s at 0.5 was the old NavigationMap estimate.
_PROVISIONAL_TABLE = {0.5: 0.396}

# Longest single autopilot MOVE.
MAX_MOVE_DISTANCE_M = 4.5   # AEGIS_CORNER_TO_CORNER_V1: was 3.0
MIN_MOVE_DISTANCE_M = 0.10


def _load():
    try:
        data = json.loads(CALIBRATION_FILE.read_text())
        table = {float(k): float(v) for k, v in data["m_per_s_by_spd"].items()
                 if float(v) > 0}
        if table:
            return table, True, data.get("cruise_spd")
    except FileNotFoundError:
        pass
    except Exception as e:
        print(f"[WARN] rover_motion: ignoring bad {CALIBRATION_FILE.name}: {e}")
    return dict(_PROVISIONAL_TABLE), False, None


SPEED_TABLE, CALIBRATED, _cruise_override = _load()
if _cruise_override:
    CRUISE_SPD = float(_cruise_override)


def m_per_s(spd):
    """Ground speed in m/s for a speed factor (sign ignored).

    Linear interpolation through the calibration table, through 0 at 0.
    Above the table, scales proportionally from the highest entry.
    """
    s = abs(float(spd))
    if s == 0:
        return 0.0
    pts = sorted(SPEED_TABLE.items())
    if s in SPEED_TABLE:
        return SPEED_TABLE[s]
    lo_s, lo_v = 0.0, 0.0
    for p_s, p_v in pts:
        if s < p_s:
            return lo_v + (p_v - lo_v) * (s - lo_s) / (p_s - lo_s)
        lo_s, lo_v = p_s, p_v
    return lo_v * s / lo_s


CRUISE_M_PER_S = round(m_per_s(CRUISE_SPD), 3)


def duration_for_distance(distance_m):
    """Seconds at CRUISE_SPD to cover distance_m (clamped)."""
    d = max(MIN_MOVE_DISTANCE_M, min(MAX_MOVE_DISTANCE_M, abs(float(distance_m))))
    return d / CRUISE_M_PER_S
