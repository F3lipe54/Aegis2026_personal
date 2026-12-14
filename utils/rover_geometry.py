"""
AEGIS rover physical envelope, measured from the LiDAR rotation axis.

AEGIS_ROVER_GEOMETRY_V1
Single source of truth for the rover's size and LiDAR position. Before this
file existed, lidar_corridor.py used width 0.762 m / LiDAR 0.00 m from the
front, while navigation_map.py used 0.9144 m / 0.1524 m, so the two disagreed
about what "fits" and where the rover body ends.

PROVISIONAL: replace with tape-measure values (see the measuring note at the
bottom), then every consumer updates together.

Frame: raw LiDAR sensor frame, +Y front, +X right, +Z up, metres.
"""

# Full outside width of the rover, wheels included.
ROVER_WIDTH_M = 0.762

# Distance from the LiDAR rotation axis forward to the front-most point
# of the rover (bumper / wheel / mount, whichever sticks out furthest).
#
# AEGIS_FRONT_BODY_FROM_SCANS_V1 (2026-12-14): was 0.00. In 20 of 24 saved
# scans (Nov 17-25, different places) the same low return strip appears
# 0.00-0.11 m ahead of the LiDAR, x -0.24..+0.38 m, 8-15 cm above the floor:
# the rover's own front edge. With 0.00 every corridor direction reported
# an obstacle at ~0.001 m and 0.0 m of travel, so autopilot could never
# drive forward. 0.12 m covers it; the old NavigationMap value was 0.1524.
# Still to confirm with a tape measure.
LIDAR_TO_FRONT_M = 0.12

# Distance from the LiDAR rotation axis back to the rear-most point.
# AEGIS_FRONT_BODY_FROM_SCANS_V1: was 0.40. Saved scans show rover returns
# back to -0.45 m across the body and a narrow centre strip to -0.60 m.
LIDAR_TO_REAR_M = 0.60

# AEGIS_SELF_MASK_FROM_SCANS_V1 (2026-12-14)
# Box (LiDAR frame) whose returns are the rover itself and are ignored as
# obstacles. Measured from returns present in >= 80% of 24 saved scans taken
# on four days in different places: x -0.26..+0.41 (left side hidden by the
# scanner housing), y -0.60..+0.12. Only used to HIDE self-returns; clearance
# planning still uses ROVER_WIDTH_M. Nothing real can be inside this box.
SELF_MASK_HALF_WIDTH_M = 0.43
SELF_MASK_FRONT_M = 0.14
SELF_MASK_REAR_M = 0.62

# Extra margin used only when HIDING the rover's own body returns
# (NavigationMap self-mask). Not used for clearance decisions.
BODY_MASK_MARGIN_M = 0.05

PHYSICALLY_VERIFIED = False

# Measuring note:
#   1. Mark the point directly under the LiDAR stepper axis on the floor.
#   2. Measure to the front-most and rear-most points along the rover's
#      centre line -> LIDAR_TO_FRONT_M, LIDAR_TO_REAR_M.
#   3. Measure the widest outside-to-outside width -> ROVER_WIDTH_M.
#   4. If the LiDAR is not on the centre line, tell Claude: a lateral
#      offset constant is needed too.
#   5. Set PHYSICALLY_VERIFIED = True.
