"""AEGIS numerical LiDAR corridor analysis.

Advisory only. Uses provisional rover dimensions.
Does not send movement commands or override collision protection.
"""

from pathlib import Path
import json
import math
import numpy as np

# Rover dimensions now come from ONE place, shared with NavigationMap.
from utils.rover_geometry import (
    ROVER_WIDTH_M,
    LIDAR_TO_FRONT_M,
    LIDAR_TO_REAR_M,
    PHYSICALLY_VERIFIED,
    SELF_MASK_HALF_WIDTH_M,
    SELF_MASK_FRONT_M,
    SELF_MASK_REAR_M,
)

SIDE_MARGIN_M = 0.12  # AEGIS_SIDE_MARGIN_012_V1: was 0.15; 0.15 turned furniture 14 cm beside the body into 'front 0 m'
STOP_MARGIN_M = 0.20  # AEGIS_MARGIN_020_V1: was 0.35; ultrasonics already stop at 35 cm

GRID_M = 0.10
MAX_ANALYSIS_M = 6.0  # AEGIS_CORNER_TO_CORNER_V1: was 4.0; see to the far corner
NEAR_FIELD_M = 0.70  # diagnostic, NOT free space


def _body_exit_m(degrees):
    """Distance from the LiDAR axis to the edge of the rover body
    along a bearing (clockwise from front, raw frame +Y front, +X right).

    AEGIS_SIDE_BUMPER_V1: previously every direction except "back"
    used LIDAR_TO_FRONT_M (0.00 m), so left/right travel distances
    were too long by half the rover width.
    """
    a = math.radians(degrees)
    dx, dy = math.sin(a), math.cos(a)
    limits = []
    if dx > 1e-9:
        limits.append((ROVER_WIDTH_M / 2) / dx)
    elif dx < -1e-9:
        limits.append((ROVER_WIDTH_M / 2) / -dx)
    if dy > 1e-9:
        limits.append(LIDAR_TO_FRONT_M / dy)
    elif dy < -1e-9:
        limits.append(LIDAR_TO_REAR_M / -dy)
    return min(limits) if limits else 0.0


def _geometry_file(cloud_file):
    cloud = Path(cloud_file)

    candidates = list(
        cloud.parent.glob(
            "perception_*/full_point_geometry.npz"
        )
    )

    if not candidates:
        raise FileNotFoundError(
            "No full_point_geometry.npz found for scan"
        )

    fresh = [
        p for p in candidates
        if p.stat().st_mtime >=
        cloud.stat().st_mtime - 3
    ]

    if not fresh:
        raise RuntimeError(
            "Geometry file appears older than current scan"
        )

    return max(
        fresh,
        key=lambda p: p.stat().st_mtime
    )


def assess_corridors(cloud_file, regions_file, npz_file=None):
    # AEGIS_SCAN_PAIRING_V1: callers pass the exact NPZ from the same scan.
    # The directory search is only a fallback for offline replays.
    if npz_file and Path(npz_file).is_file():
        npz_file = Path(npz_file)
    else:
        npz_file = _geometry_file(cloud_file)

    with np.load(
        npz_file,
        allow_pickle=False
    ) as data:

        keys = list(data.files)

        point_key = next(
            (
                k for k in (
                    "points_xyz_intensity",
                    "points_xyz",
                    "xyz",
                    "points"
                )
                if k in data
            ),
            None
        )

        if point_key is None:
            raise ValueError(
                f"Point array not found. NPZ keys: {keys}"
            )

        if "floor_z_sensor_frame" not in data:
            raise ValueError(
                f"Floor estimate not found. NPZ keys: {keys}"
            )

        points = np.asarray(
            data[point_key],
            dtype=np.float32
        )

        floor_z = float(
            np.asarray(
                data["floor_z_sensor_frame"]
            ).reshape(-1)[0]
        )

    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError(
            "Expected Nx3 or Nx4 LiDAR point array"
        )

    if not math.isfinite(floor_z):
        raise ValueError(
            "Invalid floor estimate"
        )

    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]

    finite = np.isfinite(
        points[:, :3]
    ).all(axis=1)

    # Only exclude points inside the provisional
    # physical rover body. Do not remove all close
    # returns because real obstacles can be close.
    # AEGIS_SELF_MASK_FROM_SCANS_V1: the box comes from returns seen in
    # almost every saved scan (the rover itself), not the clearance width.
    inside_body = (
        (np.abs(x) <= SELF_MASK_HALF_WIDTH_M)
        & (y >= -SELF_MASK_REAR_M)
        & (y <= SELF_MASK_FRONT_M)
    )

    # Candidate collision-height returns.
    obstacle = (
        finite
        & ~inside_body
        & (z >= floor_z + 0.08)
        & (z <= floor_z + 1.30)
    )

    # Ground evidence, not proof of driveability.
    floor = (
        finite
        & ~inside_body
        & (z >= floor_z - 0.07)
        & (z <= floor_z + 0.07)
    )

    regions = json.loads(
        Path(regions_file).read_text()
    )

    coverage = regions.get(
        "directional_point_coverage_v1", {}
    ).get("directions", {})

    directions = (
        ("front", 0),
        ("front_right", 45),
        ("right", 90),
        ("back_right", 135),
        ("back", 180),
        ("back_left", 225),
        ("left", 270),
        ("front_left", 315),
    )

    results = {}

    for name, degrees in directions:

        angle = math.radians(degrees)

        along = (
            x * math.sin(angle)
            + y * math.cos(angle)
        )

        across = (
            x * math.cos(angle)
            - y * math.sin(angle)
        )

        half_width = (
            ROVER_WIDTH_M / 2
            + SIDE_MARGIN_M
        )

        # AEGIS_BESIDE_NOT_AHEAD_V1: a return in the side margin (outside
        # the rover's own width) that is level with or behind the body's
        # front edge is BESIDE the rover, not in front of it. Driving that
        # way passes it; it only matters for turns (side ultrasonics).
        # Dec 14 run: a cabinet 0.52 m to the left read as "front 0.01 m".
        beside = (
            (np.abs(across) > ROVER_WIDTH_M / 2)
            & (along <= _body_exit_m(degrees))
        )

        corridor = (
            obstacle
            & (along > 0)
            & (along <= MAX_ANALYSIS_M)
            & (np.abs(across) <= half_width)
            & ~beside
        )

        # AEGIS_NEARFIELD_DIAGNOSTIC_V2
        # Near returns are UNKNOWN, never automatically free.
        near_mask = corridor & (along < NEAR_FIELD_M)
        near_count = int(np.count_nonzero(near_mask))

        near_nearest = (
            round(float(np.min(along[near_mask])), 3)
            if near_count else None
        )

        # AEGIS_NEARFIELD_CLASSIFICATION_V3
        # Diagnostic classification only, not an obstacle filter.
        # All original returns remain in the point cloud.
        near_low_mask = near_mask & (z < floor_z + 0.15)
        # AEGIS_SCANNER_CORE_CLASSIFICATION_V4
        # Suspected scanner-origin artifacts.
        # Diagnostic only: original points remain untouched.
        scanner_core_mask = (
            near_mask
            & (np.abs(x) <= 0.23)
            & (y >= -0.02)
            & (y <= 0.20)
            & (z >= floor_z + 0.15)
            & (z <= floor_z + 0.60)
        )

        scanner_core_count = int(
            np.count_nonzero(scanner_core_mask)
        )

        near_elevated_mask = (
            near_mask
            & (z >= floor_z + 0.15)
            & ~scanner_core_mask
        )


        # AEGIS_NEAR_DISTANCE_V1
        # Nearest close return that is NOT a suspected scanner-core echo.
        # Previously only the far (>= 0.70 m) distance was reported as
        # "nearest", so a box at 0.69 m and a wall at 2.1 m showed as
        # "obstacle 2.1 m" plus a bare near-return count.
        near_real_mask = near_mask & ~scanner_core_mask
        near_real_nearest = (
            round(float(np.min(along[near_real_mask])), 3)
            if np.any(near_real_mask) else None
        )

        near_low_count = int(np.count_nonzero(near_low_mask))
        near_elevated_count = int(np.count_nonzero(
            near_elevated_mask
        ))

        # Measure farther obstacles separately for diagnostics.
        far_mask = corridor & (along >= NEAR_FIELD_M)
        distances = along[far_mask]
        lateral = across[far_mask]

        nearest_supported = None
        nearest_sparse = None

        if distances.size:

            depth_bin = np.floor(
                distances / GRID_M
            ).astype(np.int32)

            lateral_bin = np.floor(
                (lateral + half_width) / GRID_M
            ).astype(np.int32)

            cell_id = (
                depth_bin * 100
                + lateral_bin
            )

            ids, counts = np.unique(
                cell_id,
                return_counts=True
            )

            cell_counts = dict(
                zip(ids.tolist(), counts.tolist())
            )

            strengths = np.fromiter(
                (
                    cell_counts[int(k)]
                    for k in cell_id
                ),
                dtype=np.int32,
                count=len(cell_id)
            )

            supported = distances[
                strengths >= 12
            ]

            sparse = distances[
                strengths < 12
            ]

            if supported.size:
                nearest_supported = round(
                    float(np.min(supported)), 3
                )

            if sparse.size:
                nearest_sparse = round(
                    float(np.min(sparse)), 3
                )

        candidates = [
            d for d in (
                nearest_supported,
                nearest_sparse
            )
            if d is not None
        ]

        far_nearest = (
            min(candidates)
            if candidates
            else None
        )

        # True nearest qualifying return in this corridor, near field
        # included (scanner-core echoes excluded).
        all_candidates = [
            d for d in (far_nearest, near_real_nearest)
            if d is not None
        ]
        nearest = min(all_candidates) if all_candidates else None

        ground = (
            floor
            & (along > 0.20)
            & (along < 1.60)
            & (np.abs(across) <= half_width)
        )

        floor_bins = int(
            np.unique(
                np.floor(
                    along[ground] / 0.20
                ).astype(np.int32)
            ).size
        )

        # Directional approximation; not a
        # complete swept-footprint calculation.
        bumper = _body_exit_m(degrees)

        remaining = (
            max(
                0.0,
                nearest - bumper - STOP_MARGIN_M
            )
            if nearest is not None
            else None
        )

        if nearest is None:
            status = "UNKNOWN_NO_OBSTACLE_PROOF"

        elif nearest <= bumper + STOP_MARGIN_M:
            status = "NEAR_OBSTACLE_OR_UNCERTAIN_RETURN"

        elif floor_bins < 3:
            status = "UNKNOWN_FLOOR_COVERAGE"

        elif remaining >= 0.25:
            status = "POSSIBLE_SHORT_CORRIDOR_NOT_VERIFIED"

        else:
            status = "INSUFFICIENT_STOPPING_MARGIN"

        # Unresolved close returns prevent clearance verification.
        if near_elevated_count:
            status = "LIDAR_MEASUREMENTS_CONFIRMED"
        elif near_low_count:
            status = "LOW_NEAR_FIELD_UNVERIFIED"
        elif scanner_core_count:
            status = "SCANNER_CORE_ECHO_UNVERIFIED"

        results[name] = {
            "bearing_clockwise_from_scan_front_deg": degrees,
            "nearest_supported_obstacle_m_from_lidar": nearest_supported,
            "nearest_sparse_possible_reflection_or_obstacle_m": nearest_sparse,
            "nearest_any_qualifying_return_m": nearest,
            "nearest_far_return_m": far_nearest,
            "near_field_nearest_excluding_scanner_core_m": near_real_nearest,
            "near_field_return_count": near_count,
            "near_field_low_height_returns": near_low_count,
            "near_field_elevated_returns": near_elevated_count,
            "scanner_core_candidate_returns": scanner_core_count,
            "scanner_core_physically_verified": False,
            "near_field_height_threshold_m": 0.15,
            "near_field_nearest_m": near_nearest,
            "far_analysis_starts_at_m": NEAR_FIELD_M,
            "rover_edge_from_lidar_m": round(bumper, 3),
            "motion_clearance_verified": False,
            "provisional_travel_distance_after_margin_m": (
                round(remaining, 2)
                if remaining is not None
                else None
            ),
            "floor_depth_bins_observed": floor_bins,
            "status": status,
            "region_coverage_nearest_beyond_0_7m": (
                coverage.get(name, {}).get(
                    "nearest_at_or_beyond_0_7m_xy_m"
                )
            )
        }

    report = {
        "schema": "AEGIS_ROVER_WIDTH_LIDAR_ADVISORY_V1",
        "geometry_file": str(npz_file),
        "cloud_file": str(cloud_file),
        "scan_pose_only": True,
        "physical_calibration_verified": PHYSICALLY_VERIFIED,
        "lidar_frame": "+Y front, +X right",
        "floor_z_sensor_frame_m": round(floor_z, 3),
        "provisional_envelope_m": {
            "width": ROVER_WIDTH_M,
            "lidar_to_front": LIDAR_TO_FRONT_M,
            "lidar_to_rear": LIDAR_TO_REAR_M,
            "side_margin_each": SIDE_MARGIN_M,
            "stop_margin": STOP_MARGIN_M
        },
        "reflection_handling": (
            "Sparse returns remain uncertain. "
            "They may be reflections or real obstacles. "
            "Dense reflections can also occur."
        ),
        "critical_warning": (
            "Advisory only. Dimensions, mounting, "
            "floor model and swept clearance are "
            "not physically verified. "
            "Never authorize movement from this "
            "report alone. Ultrasonic and camera "
            "hazard checks remain active."
        ),
        "directions": results
    }

    output = Path(regions_file).with_name(
        "corridor_clearance.json"
    )

    output.write_text(
        json.dumps(report, indent=2) + "\n"
    )

    return report


# ---------------------------------------------------------------------------
# AEGIS_REUSE_SCAN_V1: free travel from the rover's CURRENT pose, computed
# from the LAST scan's 3D points. A 360-degree scan already holds every
# direction, so after a short move or a turn there is no need to scan
# again: shift the old points by the dead-reckoned motion and measure the
# same rover-width strips from here, every 15 degrees.
# ---------------------------------------------------------------------------

_REUSE_CACHE = {}


def _load_scan_points(npz_file):
    """Obstacle and floor points of one scan (raw frame +Y front, +X right).

    The rover's own body and scanner-core echoes AT SCAN TIME are removed:
    once the rover has driven away, that space is empty floor.
    """
    key = str(npz_file)
    if key in _REUSE_CACHE:
        return _REUSE_CACHE[key]
    with np.load(npz_file, allow_pickle=False) as data:
        point_key = next(
            k for k in ("points_xyz_intensity", "points_xyz", "xyz", "points")
            if k in data
        )
        points = np.asarray(data[point_key], dtype=np.float32)
        floor_z = float(np.asarray(data["floor_z_sensor_frame"]).reshape(-1)[0])
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    finite = np.isfinite(points[:, :3]).all(axis=1)
    inside_body = (
        (np.abs(x) <= SELF_MASK_HALF_WIDTH_M)
        & (y >= -SELF_MASK_REAR_M)
        & (y <= SELF_MASK_FRONT_M)
    )
    scanner_core = (
        (np.abs(x) <= 0.23) & (y >= -0.02) & (y <= 0.20)
        & (z >= floor_z + 0.15) & (z <= floor_z + 0.60)
    )
    keep = finite & ~inside_body & ~scanner_core
    obstacle = keep & (z >= floor_z + 0.08) & (z <= floor_z + 1.30)
    floor = keep & (z >= floor_z - 0.07) & (z <= floor_z + 0.07)
    out = (
        np.stack([x[obstacle], y[obstacle]], axis=1),
        np.stack([x[floor], y[floor]], axis=1),
    )
    _REUSE_CACHE.clear()          # keep only the latest scan in memory
    _REUSE_CACHE[key] = out
    return out


def travel_from_pose(npz_file, forward_m, left_m, turned_left_deg,
                     step_deg=15, max_travel_m=MAX_ANALYSIS_M):
    """Free travel in every direction from the current pose.

    forward_m / left_m: rover displacement since the scan, in the SCAN's
    frame (forward = scan front). turned_left_deg: heading change since
    the scan, left positive.

    Returns a list of dicts, one per bearing (clockwise from the rover's
    CURRENT front, 0..345): bearing_deg, nearest_obstacle_m,
    provisional_travel_m (body and STOP_MARGIN_M subtracted, None if
    nothing was measured that way), floor_bins_observed.
    """
    obstacles, floor = _load_scan_points(npz_file)
    # Raw frame: +Y front, +X right. Move the origin to the rover now.
    ox, oy = obstacles[:, 0] + left_m, obstacles[:, 1] - forward_m
    fx, fy = floor[:, 0] + left_m, floor[:, 1] - forward_m
    half_width = ROVER_WIDTH_M / 2 + SIDE_MARGIN_M

    results = []
    for bearing in range(0, 360, step_deg):
        # Bearing relative to the CURRENT heading -> scan-frame bearing.
        # A left turn rotates the rover counter-clockwise, so subtract it.
        a = math.radians(bearing - turned_left_deg)
        s, c = math.sin(a), math.cos(a)
        along = ox * s + oy * c
        across = ox * c - oy * s
        bumper = _body_exit_m(bearing)
        beside = (np.abs(across) > ROVER_WIDTH_M / 2) & (along <= bumper)   # AEGIS_BESIDE_NOT_AHEAD_V1
        strip = ((along > 0) & (along <= max_travel_m)
                 & (np.abs(across) <= half_width) & ~beside)
        nearest = round(float(along[strip].min()), 3) if strip.any() else None

        f_along = fx * s + fy * c
        f_across = fx * c - fy * s
        ground = (f_along > 0.20) & (f_along < 1.60) & (np.abs(f_across) <= half_width)
        floor_bins = int(np.unique(np.floor(f_along[ground] / 0.20).astype(np.int32)).size)

        travel = (
            round(max(0.0, nearest - bumper - STOP_MARGIN_M), 2)
            if nearest is not None else None
        )
        results.append({
            "bearing_deg": bearing,
            "nearest_obstacle_m": nearest,
            "provisional_travel_m": travel,
            "floor_bins_observed": floor_bins,
        })
    return results
