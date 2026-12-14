# LLM Pilot class for rover. Provides high-level autopilot functions and holds

# AEGIS Senior Design, Created 10/22/2025

import os
import json
import time
import base64

import openai

from rover.navigation_map import NavigationMap
from utils import rover_motion as _motion  # AEGIS_MOTION_CALIBRATION_V1


# Select the new 3D LiDAR scene for Luna.
# Disabled until offline payload testing passes.
ENABLE_LIDAR_QUERY_TOOL = False
ENABLE_AUTONOMOUS_MOVEMENT = True
ENABLE_LIDAR_MAP_INGEST = True   # AEGIS_MAP_INGEST_ON_V1: re-enabled Dec 14 (frame verified via corridor math)

# AEGIS_IDLE_RECOVERY_V1
# Keeps Luna from looping scan -> no_op -> scan from the same spot.
# A completed MOVE or TURN resets all of these.
# AEGIS_LEAN_CONTEXT_V1: True = after a scan Luna gets only the measured
# corridor numbers (no 3D LiDAR images, no extra vision call, no
# calibration warnings). False = the full eight-image analysis (Nov 10+).
LEAN_LUNA_CONTEXT = True
MAX_SCANS_PER_POSE = 1        # full scans allowed before the rover moves again
SCAN_REFRESH_AFTER_S = 180.0  # ...unless the last scan is older than this
IDLE_NUDGE_CYCLES = 2         # stationary cycles before Luna is pushed to TURN
IDLE_HOLD_CYCLES = 8          # stationary cycles before a short hold
IDLE_HOLD_S = 30.0            # hold length; then one fresh scan is allowed

class Autopilot:

    # AEGIS_EXPLORE_PROMPT_V1
    # Short, consistent prompt for free exploration. Numbers that change
    # with calibration come from utils/rover_motion.py and
    # utils/rover_geometry.py. The previous 14-section prompt is in the
    # pre-change backup (aegis_backup_20261214_114638).
    system_context = f"""
You are Luna, the autonomous navigation controller of AEGIS, a six-wheel
skid-steer rover. Your mission is FREE EXPLORATION: keep the rover moving
through open space, see as much new area as possible, and never drive into
anything. You choose one tool call per step. Nobody will give you manual
instructions.

== WHAT YOU RECEIVE ==
- LATEST COMPLETED LIDAR SCAN: the measured numbers per direction
  (in full mode also images and a written description), eight directions
  relative to the rover AT SCAN TIME, clockwise:
  front 0, front_right 45, right 90, back_right 135, back 180,
  back_left 225, left 270, front_left 315 degrees.
  Per direction:
    provisional_travel_m  how far the rover can drive that way; the
                          stopping margin (0.20 m) and the rover body
                          are already subtracted. THIS IS THE NUMBER
                          YOU PLAN WITH.
    nearest_obstacle_m    closest obstacle in a rover-width corridor
                          (null = nothing within about 4 m).
    floor_bins_observed   how much floor was seen that way.
- navigation_state.since_last_scan (after the first scan): the last
  360-degree scan RE-MEASURED FROM WHERE THE ROVER IS NOW, every 15
  degrees. This replaces scanning again; it is your main input.
    estimated_travel_left_m  free travel straight ahead from here.
    best_direction           the turn and travel of the most free space.
    directions_from_here     the best options, most travel first, each
                             with turn_to_face and travel_m_from_here.
    needs_new_scan           true only after driving far (3.5 m away or
                             5 m of driving), or at
                             a new spot where the old points show no way
                             forward (only back where you came from).
    boxed_in                 no way out and the rover has not moved.
- navigation_map: estimated pose, recent_path, recent scans.
- sensor_summary: ultrasonics in cm. "no_echo" means unknown (nothing
  reflected, or the sensor missed). It is NOT an obstacle and NOT proof
  of free space. The rear sensor is usually no_echo.
- Camera images: use them to recognise WHAT things are (people, doors,
  stairs, glass, cables). The camera is low and cannot judge distance;
  never take distances from it.

Units: *_cm is centimetres, *_m is metres. 150 cm = 1.5 m.

== HOW YOUR COMMANDS RUN ==
- move_rover MOVE: drives straight at a fixed speed
  ({_motion.CRUISE_M_PER_S:.2f} m/s{"" if _motion.CALIBRATED else ", provisional estimate"}).
  You give distance_m (0.10 to {_motion.MAX_MOVE_DISTANCE_M:.1f}) and spd +1 (forward) or -1 (reverse).
- move_rover TURN: rotates in place by any multiple of 15 degrees up to
  150 (IMU measured); 165 or 180 = two turns. With then_move=true the rover
  also drives straight after the turn, the free travel re-measured at the
  new heading, all in ONE decision. This is the fastest way to explore.
  Turning LEFT by 45 degrees makes front_left the new front; turning RIGHT
  by 45 makes front_right the new front.
- The rover protects itself while moving: a forward MOVE stops on any
  valid front ultrasonic under 35 cm, a valid side under 60 cm when the
  centre has no echo, after 2 s with no valid front echo at all, or on
  old telemetry. A result with "stopped_by" tells you exactly why.
- Reverse needs a valid rear ultrasonic, which is rarely available.
  Turn instead of reversing.
- scan_environment takes about 80 s and is allowed once per position;
  it is refused until you MOVE or TURN (or the scan is 3 minutes old).
- A camera image is captured automatically after each move.

== CORE IDEA: FIND THE FREE SPACE AND DRIVE INTO IT ==
LiDAR travel_m decides WHERE to go. The camera only tells you WHAT things
are (people, hazards, doorways). Never choose a turn because of what the
camera shows; choose it from the measured travel numbers.
A good cycle is: scan -> pick the direction with the most travel ->
turn to face it in one direction -> MOVE that far -> scan again.

== DECISION PROCEDURE (follow in order) ==
1. Person or real hazard right in front (camera shows a person close,
   or a VALID front ultrasonic under 35 cm): TURN away, or no_op only if
   a person is in the way.
2. No LiDAR scan yet: scan_environment.
3. SCAN ONLY WHEN NEEDED: call scan_environment only when
   since_last_scan.needs_new_scan is true. Then scan NOW, before turning.
   Otherwise never scan: the last scan already covers this area, and a
   scan request is refused. Corners, turns and short moves are NOT
   reasons to scan; read directions_from_here instead.
4. FORWARD MOVEMENT RULE. Let T = since_last_scan.estimated_travel_left_m
   (right after a scan: the scan's front provisional_travel_m).
   - If T >= 0.25: MOVE forward with distance_m = min(T, {_motion.MAX_MOVE_DISTANCE_M:.1f}).
   - If nearest_obstacle_m is null for the direction you face and
     floor_bins_observed >= 3: MOVE forward the maximum distance_m.
   DRIVE CORNER TO CORNER: always MOVE the WHOLE measured travel in ONE
   MOVE, to the end of the open path. Never split it into short steps.
   Status words like NOT_VERIFIED, UNKNOWN_* or physically_verified=false
   describe calibration, not obstacles. They are not a reason to stop.
5. GO TO THE FREE SPACE. Forward not supported: take
   since_last_scan.best_direction (the first entry of directions_from_here)
   if its travel_m_from_here >= 0.25; take the next entry only if the
   first leads straight back along recent_path. Send ONE TURN with
   turn_degrees = its turn_to_face and then_move=true: the rover turns and
   drives the whole free path in a single decision. (Over 150 degrees:
   first TURN 90 without then_move, then the rest with then_move=true.)
   A TURN the opposite way before a MOVE or scan is refused.
   TURN BLOCKED BY A SENSOR (the result has blocked_side): do what its
   next_action says. Turn AWAY from that side, or back up 0.3 m (MOVE
   spd=-1) when something is in front. Never repeat the same blocked TURN.
6. BOXED IN (since_last_scan.boxed_in is true): turning in place and
   scanning again cannot help, because the scan already covers every
   direction. Use no_op and say that a person must move the rover.
7. (Rescans happen only through rule 3.)
8. no_op is almost never right. Use it only for a person in the way, or
   for rule 6.

== EXPLORATION HABITS ==
- Prefer directions you have not been: compare with recent_path and
  avoid going straight back the way you came.
- Never alternate LEFT, RIGHT, LEFT. Turning in place explores nothing;
  every turn should end in a MOVE.
- When a MOVE stops early (partial), read estimated_travel_left_m again:
  continue if it is still >= 0.25, otherwise go to best_direction.
- Long open corridor: keep moving forward in steps of up to
  {_motion.MAX_MOVE_DISTANCE_M:.1f} m; needs_new_scan will tell you when
  to scan.
- It is fine to be approximately right. The rover stops itself near
  obstacles; standing still explores nothing.

Explain each decision in one or two sentences with the numbers you used
(for example: "front travel 1.40 m left, moving 1.40 m").
"""
    context_msg: dict[str, str] = {"role": "system", "content": system_context}

    # Define available tools for the rover autopilot
    aegis_tools = [
        {
            "type": "function",
            "function": {
                "name": "scan_environment",
                "description": (
                    "Capture a full 360-degree LiDAR scan (about 80 s). "
                    "Only when there is no scan yet or "
                    "since_last_scan.needs_new_scan is true; otherwise it is "
                    "refused, because the last scan is re-measured from the "
                    "rover's current position automatically."
                ),
                "parameters": {
                    "type": "object",
                    "properties": {},
                    "required": []
                },
            }
        },
        {
             "type": "function",
              "function": {
                 "name": "capture_camera",
                 "description": (
                     "Capture a still image from the rover camera when visual "
                     "information would help understand the environment."
                  ),
                   "parameters": {
                       "type": "object",
                       "properties": {},
                       "required": []
                   }
             }
        },
        {
            "type": "function",
            "function": {
                "name": "move_rover",
                "description": (
                    "Move or turn the rover. MOVE drives straight for "
                    "distance_m at a fixed calibrated speed and stops itself "
                    "on a close valid ultrasonic reading. TURN rotates in "
                    "place by 15..150 degrees, measured by the IMU; with then_move=true it "
                    "then drives the free travel at the new heading."
                ),
                "parameters": {
                    "type": "object",
                    "properties": {
                        "op": {
                            "type": "string",
                            "enum": ["TURN", "MOVE"],
                            "description": "MOVE (straight) or TURN (in place)."
                        },
                        "distance_m": {
                            "type": "number",
                            "minimum": 0.1,
                            "maximum": _motion.MAX_MOVE_DISTANCE_M,
                            "description": (
                                "MOVE only: metres to drive. Use the front "
                                "provisional_travel_m or "
                                "since_last_scan.estimated_travel_left_m "
                                "(stopping margin already subtracted)."
                            )
                        },
                        "spd": {
                            "type": "number",
                            "enum": [1, -1],
                            "description": (
                                "MOVE only: 1 = forward, -1 = reverse (needs a "
                                "valid rear ultrasonic). The rover sets the "
                                "actual speed. Ignored for TURN."
                            )
                        },
                        "turn_dir": {
                            "type": "string",
                            "enum": ["LEFT", "RIGHT"],
                            "description": "TURN only: direction."
                        },
                        "then_move": {
                            "type": "boolean",
                            "description": (
                                "TURN only: after the turn, drive straight the "
                                "free travel re-measured at the new heading "
                                "(to the end of the open path). Use it whenever "
                                "you turn toward best_direction."
                            )
                        },
                        "turn_degrees": {
                            "type": "integer",
                            "enum": [15, 30, 45, 60, 75, 90, 105, 120, 135, 150],
                            "description": (
                                "TURN only: degrees, a multiple of 15 up to 150. "
                                "Use turn_to_face directly."
                            )
                        },
                    },
                    "required": ["op"]
                }
            }
        },

        {
            "type": "function",
            "function": {
                "name": "query_lidar_geometry",
                "description": (
                    "Inspect actual measured 3D LiDAR points from the "
                    "latest processed scan in a selected direction and "
                    "height layer. Returns measured distances and XYZ "
                    "evidence, not verified collision clearance. "
                    "Angles are relative to the rover at SCAN TIME. "
                    "This tool never moves the rover."
                ),
                "parameters": {
                    "type": "object",
                    "properties": {
                        "angle_deg": {
                            "type": "number",
                            "minimum": -180,
                            "maximum": 180,
                            "description": (
                                "0=front, +90=left, -90=right, "
                                "180=back, relative to scan pose."
                            )
                        },
                        "half_width_deg": {
                            "type": "number",
                            "exclusiveMinimum": 0,
                            "maximum": 20,
                            "description": (
                                "Degrees to include on each side "
                                "of the requested angle."
                            )
                        },
                        "layer": {
                            "type": "string",
                            "enum": [
                                "floor_candidate",
                                "low",
                                "mid",
                                "high",
                                "overhead"
                            ]
                        }
                    },
                    "required": [
                        "angle_deg",
                        "half_width_deg",
                        "layer"
                    ],
                    "additionalProperties": False
                }
            }
        },

        {
            "type": "function",
            "function": {
                "name": "no_op",
                "description": (
                    "Stay still this decision. Use only when no supported "
                    "forward MOVE and no TURN toward a more open "
                    "direction exists, or for a credible immediate hazard. "
                    "A TURN is usually better than no_op."
                ),
                "parameters": {
                "type": "object",
                "properties": {
                    "reason": {"type":"string", "description":"Why action is deferred."},
                    "confidence": {
                    "type":"number", "minimum":0, "maximum":1,
                    "description":"Model confidence that doing nothing is correct."
                    },
                    "needs": {
                    "type":"array",
                    "items":{"type":"string"},
                    "description":"Specific data/information needed to proceed."
                    }
                },
                "required": ["reason"]
                }
            }
        }
    ]

    def __init__(self) -> None:

        self.memory_depth = 50  # Number of past interactions to remember
        self.memory = [self.context_msg]
        self.model_name = "gpt-5.6-luna"  # LLM model to use

        # Persistent navigation/exploration state
        self.navigation_state = {
            "last_lidar_time": None,

            "current_yaw_deg": None,

            "yaw_at_last_lidar_deg": None,
            "heading_change_since_lidar_deg": 0.0,

            "recent_movements": [],

           "defer_next_scan_after_turn": False,
           "last_turn_dir": None,
           "turn_blocked": None,

            # AEGIS_IDLE_RECOVERY_V1
            # Both reset when a MOVE or TURN actually completes.
            "idle_cycles": 0,
            "scans_since_motion": 0,
            "idle_hold_until": None,

        }

        self.navigation_map = NavigationMap()
        self.latest_lidar_geometry_file = None

        # AEGIS_SINCE_SCAN_V1
        self.scan_pose = None
        self.latest_scan_npz = None   # AEGIS_REUSE_SCAN_V1
        self.driven_since_scan_m = 0.0
        self.latest_corridor_directions = None

        # AEGIS_DECISION_LOG_V1: one JSON line per event in
        # <trip folder>/luna_decisions.jsonl
        self.decision_log_path = None
        self.decision_cycle = 0

        # Latest direct raw LiDAR sample sent to Luna.
        #
        # Only ONE raw sample is kept in model memory because each
        # ~16.8k-point sample uses roughly 400k input tokens.
        self.latest_raw_lidar_message = None

        # Connect API account to client
        self.client = openai.OpenAI(
        api_key=os.getenv("OPENAI_API_KEY")
        )



    def add_lidar_evidence(self, evidence):
        """Luna analyzes 4 images once per new LiDAR scan."""

        from pathlib import Path

        summary_file = Path(
            evidence["summary_file"]
        )

        summary = json.loads(
            summary_file.read_text(
                encoding="utf-8"
            )
        )

        # AEGIS_CORRIDOR_VISION_HANDOFF_V1
        # Include measured numerical LiDAR distances in
        # the same evidence sent for eight-image analysis.
        corridor = evidence.get("lidar_corridor_assessment")

        if isinstance(corridor, dict) and isinstance(summary, dict):
            directions = corridor.get("directions", {})
            compact = {}

            for name in (
                "front", "front_right", "right",
                "back_right", "back", "back_left",
                "left", "front_left"
            ):
                d = directions.get(name, {})
                compact[name] = {
                    # AEGIS_NEAR_DISTANCE_V1: both distances, labelled.
                    "nearest_obstacle_m": d.get(
                        "nearest_any_qualifying_return_m"
                    ),
                    "near_field_nearest_m": d.get(
                        "near_field_nearest_excluding_scanner_core_m"
                    ),
                    "far_obstacle_m": d.get(
                        "nearest_far_return_m"
                    ),
                    "supported_obstacle_m": d.get(
                        "nearest_supported_obstacle_m_from_lidar"
                    ),
                    "provisional_travel_m": d.get(
                        "provisional_travel_distance_after_margin_m"
                    ),
                    "status": d.get("status"),
                    "near_low_returns": d.get(
                        "near_field_low_height_returns"
                    ),
                    "near_elevated_returns": d.get(
                        "near_field_elevated_returns"
                    ),
                    "possible_scanner_echoes": d.get(
                        "scanner_core_candidate_returns"
                    ),
                    "floor_bins_observed": d.get(
                        "floor_depth_bins_observed"
                    )
                }

            # AEGIS_SINCE_SCAN_V1
            self.latest_corridor_directions = compact

            summary["numerical_lidar_corridor_advisory"] = {
                "priority": (
                    "Use numerical 3D LiDAR geometry for "
                    "distance assessment, while retaining "
                    "camera and ultrasonic hazard checks."
                ),
                "rover_width_m": corridor.get(
                    "provisional_envelope_m", {}
                ).get("width"),
                "front_lidar_offset_m": corridor.get(
                    "provisional_envelope_m", {}
                ).get("lidar_to_front"),
                "physically_verified": corridor.get(
                    "physical_calibration_verified", False
                ),
                "distance_fields": (
                    "nearest_obstacle_m is the closest qualifying "
                    "return in the rover-width corridor, near field "
                    "included. near_field_nearest_m is the closest "
                    "return under 0.70 m (scanner echoes excluded). "
                    "far_obstacle_m is the closest return at or "
                    "beyond 0.70 m. Plan with nearest_obstacle_m."
                ),
                "interpretation": (
                    "Distances are metres from the LiDAR along "
                    "each direction, inside a rover-width "
                    "corridor. provisional_travel_m already "
                    "subtracts the 0.20 m stopping margin; use it "
                    "with the FORWARD MOVEMENT RULE in the system prompt. "
                    "Status labels are advisory. Camera has no "
                    "calibrated depth."
                ),
                "directions": compact
            }

            front = compact["front"]
            print(
                "[LIDAR HANDOFF] Numerical geometry "
                "added to Luna's eight-image analysis.",
                "Front nearest:",
                front["nearest_obstacle_m"],
                "m | near:",
                front["near_field_nearest_m"],
                "m | far:",
                front["far_obstacle_m"],
                "m | Status:",
                front["status"]
            )
        else:
            print(
                "[LIDAR HANDOFF] Numerical corridor "
                "not available in scan evidence."
            )

        if LEAN_LUNA_CONTEXT and isinstance(corridor, dict) and isinstance(summary, dict):
            self._add_lean_lidar_message(compact)
            return

        image_paths = evidence["views"]

        prompt = (
            "Analyze one completed AEGIS LiDAR scan. "
            "Four directional images are depth-colored "
            "LiDAR point clouds, not photographs. "
            "Other images provide rich roof-cut geometry, "
            "two navigation maps, and perception layers. "
            "Empty-looking space is UNKNOWN, not verified clear. "
            "Provisional sensor axes: +Y front, +X right, "
            "-X left, -Y back. "
            "The scan-local maps and perception-layer image are "
            "drawn with the rover front pointing up. "
            "Orange means near returns, not necessarily "
            "the rover. Missing returns mean UNKNOWN. "
            "Describe visible structures and compare "
            "them to measured regions. "
            "Do not invent object identities or claim verified safe corridors. "
            "Describe candidate travel directions using measured 3D "
            "obstacles, heights, directional distances and uncertainty. "
            "Do not treat missing returns as free space or suggest motor commands. "
            "Be concise and state uncertainties.\n\n"
        )

        content = [{
            "type": "text",
            "text": (
                prompt
                + json.dumps(
                    summary,
                    separators=(",", ":")
                )
            )
        }]

        for name in (
            "front",
            "right",
            "left",
            "back",
            "roofcut_topdown",
            "map_topdown",
            "map_white",
            "perception_layers"
        ):
            image_path = image_paths.get(name)

            # AEGIS_LEAN_RENDER_V1: lean scans skip most images; send
            # the ones that exist instead of failing the whole analysis.
            if not image_path or not os.path.isfile(image_path):
                continue

            content.extend([
                {
                    "type": "text",
                    "text": {
                        "front": "3D LiDAR FRONT, 105-degree view",
                        "right": "3D LiDAR RIGHT, 105-degree view",
                        "left": "3D LiDAR LEFT, 105-degree view",
                        "back": "3D LiDAR BACK, 105-degree view",
                        "roofcut_topdown": (
                            "All-return roof-cut top-down geometry, "
                            "sensor-relative Z -0.49 to +1.50 m."
                        ),
                        "map_topdown": (
                            "Dark scan-local navigation map, "
                            "front up, right right, 10 cm cells."
                        ),
                        "map_white": (
                            "White persistent navigation map, "
                            "including available pose history."
                        ),
                        "perception_layers": (
                            "Height-aware 3D LiDAR perception layers."
                        )
                    }[name]
                },
                {
                    "type": "image_url",
                    "image_url": {
                        "url": (
                            "data:image/png;base64,"
                            + self.encode_image(
                                image_path
                            )
                        ),
                        "detail": "high"
                    }
                }
            ])

        # One analysis call, WITHOUT rover tools.
        response = (
            self.client.chat.completions.create(
                model=self.model_name,
                messages=[
                    {
                        "role": "system",
                        "content": (
                            "Analyze LiDAR evidence read-only. "
                            "Never control hardware."
                        )
                    },
                    {
                        "role": "user",
                        "content": content
                    }
                ],
                max_completion_tokens=800,
                reasoning_effort="none"
            )
        )

        description = (
            response.choices[0].message.content
            or ""
        )

        if not description.strip():
            raise RuntimeError(
                "Luna returned no LiDAR description"
            )

        source = Path(
            evidence["source_cloud"]
        )

        saved_description = (
            summary_file.parent /
            f"{source.stem}_luna_vision.txt"
        )

        saved_description.write_text(
            description,
            encoding="utf-8"
        )

        # Normal decisions receive text, not the
        # four encoded images over and over.
        message = {
            "role": "user",
            "content": (
                "LATEST COMPLETED LIDAR OBSERVATION "
                "(rover-relative at scan time). Apply the "
                "FORWARD MOVEMENT RULE in the system prompt.\n"
                + json.dumps(
                    summary,
                    separators=(",", ":")
                )
                + "\nLUNA VISUAL INTERPRETATION:\n"
                + description
            )
        }

        previous = getattr(
            self,
            "latest_lidar_evidence_message",
            None
        )

        if previous is not None:
            self.memory = [
                item
                for item in self.memory
                if item is not previous
            ]

        self.update_memory(message)

        self.latest_lidar_evidence_message = (
            message
        )

        print(
            "[AI] Luna analyzed eight LiDAR images."
        )

        print(
            "[AI] Description saved:",
            saved_description
        )



    def _add_lean_lidar_message(self, compact):
        """AEGIS_LEAN_CONTEXT_V1: the scan as a few numbers per direction."""
        lean = {}
        for name, d in compact.items():
            lean[name] = {
                "provisional_travel_m": d.get("provisional_travel_m"),
                "nearest_obstacle_m": d.get("nearest_obstacle_m"),
                "floor_bins_observed": d.get("floor_bins_observed"),
            }
        best = max(
            (n for n in lean if isinstance(lean[n]["provisional_travel_m"], (int, float))),
            key=lambda n: lean[n]["provisional_travel_m"],
            default=None,
        )
        message = {
            "role": "user",
            "content": (
                "LATEST COMPLETED LIDAR SCAN (rover-relative at scan time). "
                "provisional_travel_m = how far the rover can drive that way (body and "
                "safety margin already subtracted). Most free space: "
                f"{best} ({lean[best]['provisional_travel_m'] if best else None} m). "
                "Use since_last_scan.directions_from_here after moving or "
                "turning.\n"
                + json.dumps(lean, separators=(",", ":"))
            ),
        }
        previous = getattr(self, "latest_lidar_evidence_message", None)
        if previous is not None:
            self.memory = [m for m in self.memory if m is not previous]
        self.update_memory(message)
        self.latest_lidar_evidence_message = message
        print(f"[AI] Lean LiDAR context sent (most free space: {best}).")

    @staticmethod
    def _image_problem(filename):
        """None if the file looks like a usable JPEG/PNG, else why not."""
        try:
            size = os.path.getsize(filename)
            if size < 1024:
                return f"file is {size} bytes"
            with open(filename, "rb") as f:
                head = f.read(8)
            if not (head.startswith(b"\xff\xd8\xff")
                    or head.startswith(b"\x89PNG\r\n\x1a\n")):
                return "not a JPEG or PNG"
        except OSError as exc:
            return f"unreadable: {exc}"
        return None

    def encode_image(self, filename):
        with open(filename, "rb") as image_file:
            return base64.b64encode(image_file.read()).decode("utf-8")








    def add_camera_observation(
        self,
        filename,
        context="post_movement",
        detail="low"
    ):
        """
        Add a camera image to Luna's navigation memory.

        context:
            post_movement
            post_lidar
            requested
        """

        if not filename or not os.path.exists(filename):
            print(
                "[AI] Camera observation file unavailable."
            )
            return

        # AEGIS_CAMERA_IMAGE_CHECK_V1: 12 of 419 saved camera files were
        # 0 bytes. An empty or broken image in memory makes EVERY later
        # model request fail (400 invalid_base64) until it is trimmed.
        problem = self._image_problem(filename)
        if problem:
            print(f"[AI] Camera image skipped ({problem}): {filename}")
            self._log("camera_image_skipped", file=str(filename), problem=problem)
            self.update_memory({
                "role": "user",
                "content": (
                    "Camera capture failed (" + problem + "); no new "
                    "image this time. Decide from LiDAR and ultrasonics."
                )
            })
            return

        context_text = {
            "post_movement": (
                "Fresh camera image captured immediately after the "
                "rover's most recent movement. Use it to verify the "
                "current travel corridor, obstacles, openings, and "
                "scene continuity."
            ),

            "post_lidar": (
                "Fresh camera image captured immediately after the "
                "latest LiDAR scan. Compare it with the eight-view "
                "LiDAR package, ultrasonic readings, and the persistent "
                "map to interpret the current environment."
            ),

            "requested": (
                "Fresh camera image requested for navigation. "
                "Use it with the current LiDAR information, "
                "ultrasonics, map, heading, and movement history."
            )
        }.get(
            context,
            "Fresh rover camera image for navigation."
        )

        image_base64 = self.encode_image(
            filename
        )

        self.update_memory({
            "role": "user",
            "content": [
                {
                    "type": "text",
                    "text": context_text
                },
                {
                    "type": "image_url",
                    "image_url": {
                        "url":
                            "data:image/jpeg;base64,"
                            + image_base64,
                        "detail":
                            detail
                    }
                }
            ]
        })
    
    def update_navigation_state_from_telemetry(self, telemetry):

        if not isinstance(telemetry, dict):
            return

        imu = telemetry.get("imu", {})
        yaw = imu.get("yaw_deg")

        if not isinstance(yaw, (int, float)):
            return

        self.navigation_state["current_yaw_deg"] = yaw

        yaw_at_scan = self.navigation_state["yaw_at_last_lidar_deg"]

        if yaw_at_scan is not None:

            # Shortest signed angle between current heading
            # and heading at the last LiDAR scan.
            heading_change = (
                (yaw - yaw_at_scan + 180) % 360
            ) - 180

            self.navigation_state[
                "heading_change_since_lidar_deg"
            ] = round(heading_change, 1)

    def summarize_telemetry(self, telemetry):
        """
        Return only the ultrasonic sensor data needed for navigation.
        """

        if not isinstance(telemetry, dict):
            return {
                "ultrasonic": {
                    "front_left_cm": None,
                    "front_center_cm": None,
                    "front_right_cm": None,
                    "rear_cm": None,
                    "lidar_mount_cm": None
                },
                "telemetry_valid": False
            }

        ultrasonics = telemetry.get("ultrasonics", {}) or {}

        # AEGIS_NO_ECHO_LABEL_V1
        # The Mega reports 0 cm when a sensor hears no echo. Luna was
        # reading that as "obstacle at 0 cm" and refusing to move.
        # Same 2-400 cm validity window as UART.valid_cm().
        def _reading(key):
            value = ultrasonics.get(key)
            try:
                d = float(value)
            except (TypeError, ValueError):
                return "no_echo"
            if d != d or not 2.0 <= d <= 400.0:
                return "no_echo"
            return round(d, 1)

        return {
            "ultrasonic": {
                "front_left_cm": _reading("left_cm"),
                "front_center_cm": _reading("center_cm"),
                "front_right_cm": _reading("right_cm"),
                "rear_cm": _reading("rear_cm"),
                "lidar_mount_cm": _reading("lidar_cm")
            },
            "ultrasonic_note": (
                "no_echo = nothing reflected within 4 m or the sensor "
                "missed; UNKNOWN, not an obstacle."
            ),
            "telemetry_valid": True
        }
    

    def _query_lidar_geometry(
        self, angle_deg, half_width_deg=2.0, layer="mid"
    ):
        """Inspect measured XYZ points without controlling movement."""
        import math
        import numpy as np
        from rover.aegis_lidar_scene import query_sector

        allowed_layers = {
            "floor_candidate", "low", "mid", "high", "overhead"
        }

        try:
            angle = float(angle_deg)
            half_width = float(half_width_deg)
        except (TypeError, ValueError):
            return {
                "status": "invalid_query",
                "reason": "Angle and width must be numbers"
            }

        if (
            not math.isfinite(angle)
            or not -180 <= angle <= 180
            or not math.isfinite(half_width)
            or not 0 < half_width <= 20
            or layer not in allowed_layers
        ):
            return {
                "status": "invalid_query",
                "reason": "Invalid angle, half-width, or layer"
            }

        filename = getattr(
            self, "latest_lidar_geometry_file", None
        )

        if not filename or not os.path.isfile(filename):
            return {
                "status": "no_geometry",
                "reason": "No processed full scan available"
            }

        try:
            with np.load(filename, allow_pickle=False) as npz:
                points = npz["points_xyz_intensity"]
                floor_z = float(npz["floor_z_sensor_frame"])

            measurement = query_sector(
                points, floor_z, angle, half_width, layer
            )
        except (OSError, ValueError, KeyError) as exc:
            return {
                "status": "query_error",
                "reason": str(exc)
            }

        state = getattr(self, "navigation_state", {}) or {}
        scan_time = state.get("last_lidar_time")

        age = (
            round(max(0.0, time.time() - scan_time), 1)
            if isinstance(scan_time, (int, float))
            else None
        )

        return {
            "status": "ok",
            "frame": "rover-local at scan time",
            "scan_age_s": age,
            "heading_change_since_scan_deg": state.get(
                "heading_change_since_lidar_deg"
            ),
            "direction_deg": angle,
            "half_width_deg": half_width,
            "height_layer": layer,
            "floor_z_estimated_m": floor_z,
            "measurement": measurement,
            "warning": (
                "Measured returns only. Missing returns are "
                "UNKNOWN, not clear. No movement authorization."
            )
        }



    def _handle_lidar_scan(self, call, scanner, ugv_cam, dump_folder, get_current_telemetry):

        if self.navigation_state.get(
            "defer_next_scan_after_turn",
            False
        ):
            print(
                "[AI] LiDAR scan deferred once after TURN. "
                "Reuse existing geometry, camera, ultrasonics, "
                "heading, and map first."
            )

            # Only defer ONE scan request.
            self.navigation_state[
                "defer_next_scan_after_turn"
            ] = False

            self.update_memory({
                "role": "tool",
                "tool_call_id": call.id,
                "content": json.dumps({
                    "status": "scan_deferred",
                    "reason": (
                        "One immediate post-turn LiDAR request was deferred. "
                        "First reconsider the existing LiDAR geometry, "
                        "fresh camera image, ultrasonics, heading, and map. "
                        "If important geometric uncertainty still remains "
                        "after reconsideration, a subsequent scan request "
                        "is permitted."
                    )
                })
            })

            # AEGIS_SCAN_BUDGET_V2: deferred, no scan taken.
            return False
    
        print("Starting LiDAR scan...")

        from rover.aegis_scan_package import (
            build_scan_package
        )

        lidar_filename = scanner.scan(
            filepath=dump_folder,
            visualize=True
        )

        if (
            not lidar_filename
            or not os.path.isfile(lidar_filename)
        ):
            raise RuntimeError(
                "LiDAR scan did not save correctly"
            )

        evidence = build_scan_package(
            lidar_filename,
            perception_files=getattr(
                scanner, "last_visualizations", None
            ),
            # AEGIS_LEAN_RENDER_V1: lean Luna reads numbers, not images.
            render_images=not LEAN_LUNA_CONTEXT
        )

        if "perception_layers" not in evidence["views"]:
            raise RuntimeError(
                "Fresh perception layer missing from scan package"
            )

        lidar_views = {
            **evidence["views"],
            "measured_regions": evidence["summary_file"]
        }

        # AEGIS_SCAN_PAIRING_V1: the exact NPZ from THIS scan.
        self.latest_lidar_geometry_file = evidence.get(
            "full_geometry_file"
        )

        print(
            "[AI] New measured regions:",
            evidence["region_count"]
        )

        print(
            "[AI] Perception preparation time:",
            evidence["render_and_group_seconds"]
        )


        print(
            "[AI] LiDAR input files:"
        )

        for view_name, view_file in lidar_views.items():
            print(
                f"    {view_name}: {view_file}"
            )

        summary = None

        print()

        self.navigation_state[
            "last_lidar_time"
        ] = time.time()

        self.navigation_state[
            "yaw_at_last_lidar_deg"
        ] = (
            self.navigation_state[
                "current_yaw_deg"
            ]
        )

        self.navigation_state[
            "heading_change_since_lidar_deg"
        ] = 0.0

        # AEGIS_REUSE_SCAN_V1: set again below once the corridor is built.
        self.latest_scan_npz = None
        self.driven_since_scan_m = 0.0

        # AEGIS_SINCE_SCAN_V1: where the rover was when this scan was taken.
        self.scan_pose = (
            self.navigation_map.x_m,
            self.navigation_map.y_m,
            self.navigation_map.heading_deg,
        )

        # Pause incompatible map ingestion until calibrated.
        if ENABLE_LIDAR_MAP_INGEST:
            self.navigation_map.add_lidar_scan(
                filename=lidar_filename,
                summary=summary,
                visualization_files=lidar_views,
                scan_frame="lidar_provisional"
            )
            if self.navigation_map_file:
                self.navigation_map.render_map_png(
                    self.navigation_map_file
                )

            if evidence["views"].get("map_white"):
                self.navigation_map.render_map_png(
                    evidence["views"]["map_white"]
                )
        else:
            print(
                "[MAP] LiDAR map ingest paused: "
                "coordinate frames unverified."
            )

        self.update_memory({
            "role": "tool",
            "tool_call_id": call.id,
            "content": json.dumps({
                "status":
                    "scan_saved",

                "file_path":
                    lidar_filename,

                "lidar_geometry":
                    (
                        "This scan is provided as four depth-colored 3D LiDAR views "
                        "and measured connected-surface regions. "
                        "The sensor frame is provisional (+Y front, +X right), "
                        "and the legacy navigation map is not synchronized. "
                        "These observations inform the autonomous decision loop; "
                        "the existing movement checks still apply."
                    ),

                "navigation_map":
                    self.navigation_map.get_ai_context()
            })
        })

        # AEGIS_NUMERICAL_CORRIDOR_V1
        # Add numerical LiDAR geometry to existing
        # scan evidence. Advisory; no motor changes.
        try:
            import json as _corridor_json
            from pathlib import Path as _CorridorPath
            from rover.lidar_corridor import assess_corridors

            # AEGIS_SCAN_PAIRING_V1
            # Use the files from the scan that just finished, instead of
            # the newest geometry_regions.json in ANY trip folder.
            region_file = _CorridorPath(evidence["summary_file"])
            cloud_file = lidar_filename

            if not region_file.is_file():
                raise FileNotFoundError(
                    f"Geometry report missing: {region_file}"
                )

            corridor = assess_corridors(
                cloud_file,
                region_file,
                npz_file=evidence.get("full_geometry_file")
            )

            # AEGIS_REUSE_SCAN_V1: keep this scan's points for re-measuring
            # free travel from later poses without scanning again.
            npz_path = evidence.get("full_geometry_file")
            if npz_path and _CorridorPath(npz_path).is_file():
                self.latest_scan_npz = str(npz_path)

            if isinstance(evidence, dict):
                evidence["lidar_corridor_assessment"] = corridor
            else:
                print(
                    "[LIDAR CORRIDOR] Evidence format "
                    "needs integration review."
                )

            front = corridor["directions"]["front"]

            print(
                "[LIDAR CORRIDOR] FRONT:",
                front["status"],
                "| obstacle:",
                front["nearest_any_qualifying_return_m"],
                "m | tentative travel:",
                front["provisional_travel_distance_after_margin_m"],
                "m"
            )

            print(
                "[LIDAR CORRIDOR] Report saved:",
                region_file.with_name(
                    "corridor_clearance.json"
                )
            )

        except Exception as exc:
            print(
                "[LIDAR CORRIDOR] Analysis unavailable:",
                exc
            )

        self.add_lidar_evidence(evidence)

        print(
            "[AI] GPT requested LiDAR scan. "
            "Scan complete and summarized. "
            f"for {call.id}"
        )

        # ------------------------------------------
        # AUTOMATIC CAMERA CAPTURE AFTER LIDAR
        # ------------------------------------------

        if (
            ugv_cam is not None
            and ugv_cam.connected
        ):

            print(
                "[AI] Capturing camera image "
                "after LiDAR scan."
            )

            camera_filename = (
                ugv_cam.capture_image(
                    filepath=dump_folder
                )
            )

            if camera_filename is not None:

                print(
                    f"[AI] Camera image saved: "
                    f"{camera_filename}"
                )

                self.add_camera_observation(
                    camera_filename,
                    context="post_lidar",
                    detail="high"
                )

                print(
                    "[AI] Fresh post-LiDAR camera image "
                    "added to navigation memory."
                )

            else:

                print(
                    "[AI] Camera capture failed "
                    "after LiDAR scan."
                )

        else:

            print(
                "[AI] Camera not connected, "
                "skipping capture after LiDAR scan."
            )

        # ------------------------------------------
        # FRESH SENSOR STATE
        # ------------------------------------------

        fresh_telemetry = (
            get_current_telemetry()
        )

        if isinstance(
            fresh_telemetry,
            dict
        ):

            self.update_navigation_state_from_telemetry(
                fresh_telemetry
            )

            fresh_sensor_summary = (
                self.summarize_telemetry(
                    fresh_telemetry
                )
            )

            self.update_memory({
                "role": "user",
                "content": json.dumps({
                    "fresh_sensor_summary":
                        fresh_sensor_summary,

                    "current_yaw_deg":
                        self.navigation_state[
                            "current_yaw_deg"
                        ],

                    "observation":
                        (
                            "Fresh sensor state immediately "
                            "after the LiDAR scan and camera "
                            "capture."
                        )
                })
            })

            print(
                "[AI] Updated memory with fresh "
                "post-LiDAR sensor state."
            )

        else:

            print(
                "[AI] Failed to retrieve fresh telemetry "
                "after LiDAR scan."
            )

        # AEGIS_SCAN_BUDGET_V2: a real scan was taken.
        return True


    def _handle_camera_capture(
        self,
        call,
        ugv_cam,
        dump_folder
    ):
        """
        Handle an explicit camera request from Luna.
        """

        print(
            "[AI] GPT requested camera capture."
        )

        # ------------------------------------------
        # CAMERA AVAILABLE?
        # ------------------------------------------

        if (
            ugv_cam is None
            or not ugv_cam.connected
        ):

            self.update_memory({
                "role": "tool",
                "tool_call_id": call.id,
                "content": json.dumps({
                    "status": "failed",
                    "reason": "Camera is not connected"
                })
            })

            return

        # ------------------------------------------
        # CAPTURE IMAGE
        # ------------------------------------------

        filename = ugv_cam.capture_image(
            filepath=dump_folder
        )

        if filename is None:

            self.update_memory({
                "role": "tool",
                "tool_call_id": call.id,
                "content": json.dumps({
                    "status": "failed",
                    "reason": "Camera capture failed"
                })
            })

            return

        print(
            f"[AI] Camera image saved: {filename}"
        )

        # ------------------------------------------
        # TOOL RESULT
        # ------------------------------------------

        self.update_memory({
            "role": "tool",
            "tool_call_id": call.id,
            "content": json.dumps({
                "status": "image_saved",
                "file_path": filename
            })
        })

        # ------------------------------------------
        # SEND IMAGE TO LUNA
        # ------------------------------------------

        self.add_camera_observation(
            filename,
            context="requested",
            detail="low"
        )

        print(
            "[AI] GPT requested camera capture. "
            f"Image saved and sent to GPT for {call.id}"
        )


    def _handle_lidar_geometry_query(self, call):
        """Handle a read-only LiDAR measurement request."""

        try:
            args = json.loads(
                call.function.arguments or "{}"
            )

            if not isinstance(args, dict):
                raise ValueError("Expected a JSON object")

            result = self._query_lidar_geometry(
                angle_deg=args.get("angle_deg"),
                half_width_deg=args.get(
                    "half_width_deg", 2.0
                ),
                layer=args.get("layer", "mid")
            )

        except (ValueError, TypeError) as exc:
            result = {
                "status": "invalid_query",
                "reason": str(exc)
            }

        self.update_memory({
            "role": "tool",
            "tool_call_id": call.id,
            "content": json.dumps(result)
        })


    def _handle_unknown_tool(
        self,
        call,
        name
    ):
        """
        Record an unsupported tool request.
        """

        print(
            f"[ERR] GPT requested unknown tool: {name}."
        )

        self.update_memory({
            "role": "tool",
            "tool_call_id": call.id,
            "content": json.dumps({
                "status": "failed",
                "reason": f"Unknown tool: {name}"
            })
        })


    def _build_navigation_context(
        self,
        telemetry
    ):
        """
        Build the compact navigation state sent to Luna.

        Full rover telemetry is still recorded elsewhere.
        Luna receives only navigation-relevant information.
        """

        self.update_navigation_state_from_telemetry(
            telemetry
        )

        sensor_summary = self.summarize_telemetry(
            telemetry
        )

        navigation_state = dict(
            self.navigation_state
        )

        delta = navigation_state.get(
            "heading_change_since_lidar_deg"
        )
        if isinstance(delta, (int, float)):
            navigation_state["lidar_heading_reuse"] = {
                "heading_change_left_positive_deg": delta,
                "current_front_in_old_scan_clockwise_deg":
                    round(-delta, 1),
                "old_scan_front_from_current_clockwise_deg":
                    round(delta, 1),
                "full_360_scan_still_usable_after_turn": True
            }

        last_lidar_time = navigation_state.pop(
            "last_lidar_time",
            None
        )

        if last_lidar_time is None:

            navigation_state[
                "last_lidar_age_s"
            ] = None

        else:

            navigation_state[
                "last_lidar_age_s"
            ] = round(
                time.time()
                - last_lidar_time,
                1
            )

        since_scan = self._since_last_scan()
        if since_scan is not None:
            navigation_state["since_last_scan"] = since_scan

        return {
            "sensor_summary":
                sensor_summary,

            "navigation_state":
                navigation_state,

            "navigation_map":
                self.navigation_map.get_ai_context()
        }

    # AEGIS_SINCE_SCAN_V1
    _SCAN_BEARINGS = (
        ("front", 0), ("front_right", 45), ("right", 90),
        ("back_right", 135), ("back", 180), ("back_left", 225),
        ("left", 270), ("front_left", 315),
    )

    def _turn_guard(self, call, state):
        """AEGIS_TURN_GUARD_V1: stop Luna turning in place on stale data.

        Returns a refusal dict for the tool result, or None to allow.
        - The rover moved since the scan and no direction is measured from
          here (needs_new_scan, not boxed_in): scan before turning.
        - TURN in the opposite direction of the previous TURN with no MOVE
          or scan in between: refused (that is the LEFT/RIGHT loop).
        """
        try:
            args = json.loads(call.function.arguments or "{}")
        except Exception:
            return None
        if str(args.get("op", "")).upper() != "TURN":
            return None
        turn_dir = str(args.get("turn_dir", "")).upper()
        ss = self._since_last_scan() or {}

        last_scan = state.get("last_lidar_time")
        scan_allowed = (
            last_scan is None
            or time.time() - last_scan > SCAN_REFRESH_AFTER_S
            or state.get("scans_since_motion", 0) < MAX_SCANS_PER_POSE
        )
        if (ss.get("needs_new_scan") and not ss.get("boxed_in")
                and scan_allowed):
            return {
                "status": "scan_first",
                "reason": (
                    "The rover has moved since the last scan, so no "
                    "direction is measured from here. Turning now would be "
                    "a guess."
                ),
                "next_action": "Call scan_environment now, then go to the "
                               "direction with the most travel_m.",
            }

        # AEGIS_TURN_AWAY_V1: the same TURN that an ultrasonic just
        # stopped would fail again at once (runs 13:41/13:48 repeated it).
        tb = self.navigation_state.get("turn_blocked")
        if tb and turn_dir and turn_dir == tb.get("turn_dir"):
            return {
                "status": "turn_blocked",
                "reason": (
                    f"Your last TURN {turn_dir} was stopped by the "
                    f"{tb.get('side')} ultrasonic and the rover has not "
                    "moved since. It would stop again."
                ),
                "next_action": tb.get("next_action"),
            }

        last = self.navigation_state.get("last_turn_dir")
        if last and turn_dir and turn_dir != str(last).upper():
            return {
                "status": "no_turning_back",
                "reason": (
                    f"Your previous TURN was {last}. Turning {turn_dir} "
                    "now undoes it without moving: that is the LEFT/RIGHT "
                    "loop."
                ),
                "next_action": (
                    f"Either keep turning {last} toward the target "
                    "direction, MOVE forward if the faced direction has "
                    "0.25 m or more of travel, or scan_environment."
                ),
            }
        return None

    def _since_last_scan(self):
        """How the rover has moved since the latest scan, and how much of
        the scan's measured travel is left in the direction it now faces.

        Dead-reckoning estimate: Luna gets the subtraction done for her
        instead of doing it from the raw path.
        """
        if self.scan_pose is None:
            return None
        import math

        sx, sy, sh = self.scan_pose
        nm = self.navigation_map
        dx, dy = nm.x_m - sx, nm.y_m - sy
        moved = math.hypot(dx, dy)

        # Heading change, left positive, from the map (IMU-measured turns).
        turned = ((nm.heading_deg - sh + 180.0) % 360.0) - 180.0

        # AEGIS_REUSE_SCAN_V1: re-measure every direction from HERE using
        # the last scan's 3D points. Falls back to the 8 scan strips below.
        if getattr(self, "latest_scan_npz", None):
            try:
                return self._since_scan_from_points(dx, dy, sh, moved, turned)
            except Exception as exc:
                print("[AI] Scan reuse failed, using scan strips:", str(exc)[:120])
        # The scan bearings are clockwise-positive.
        cw = (-turned) % 360.0
        name, bearing = min(
            self._SCAN_BEARINGS,
            key=lambda nb: min(abs(cw - nb[1]), 360 - abs(cw - nb[1]))
        )
        off = min(abs(cw - bearing), 360 - abs(cw - bearing))

        # Progress along the CURRENT heading since the scan.
        h = math.radians(nm.heading_deg)
        progress = dx * math.cos(h) + dy * math.sin(h)

        out = {
            "moved_m": round(moved, 2),
            "turned_left_deg": round(turned, 1),
            "now_facing_scan_direction": name,
            "facing_offset_from_that_direction_deg": round(off, 1),
            "progress_along_current_heading_m": round(progress, 2),
        }

        dirs = self.latest_corridor_directions or {}
        d = dirs.get(name) or {}
        travel = d.get("provisional_travel_m")
        if isinstance(travel, (int, float)) and off <= 15.0:
            out["estimated_travel_left_m"] = round(max(0.0, travel - max(0.0, progress)), 2)
        elif off > 15.0:
            out["estimated_travel_left_m"] = None
            out["note"] = (
                "Heading is between scan directions; turn to line up "
                "with one (multiples of 45 deg) or scan again."
            )

        # AEGIS_TURN_PLAN_V1: the turn needed to face each scan direction,
        # computed here so Luna doesn't have to (the Dec 14 replay showed
        # her turning RIGHT three times, then LEFT twice).
        #
        # AEGIS_CORRIDOR_OFFSET_V1: each direction was measured along a
        # rover-width strip starting at the SCAN position. After driving,
        # a direction only still counts if the rover is within
        # MAX_CORRIDOR_OFFSET_M of that strip's centre line; otherwise its
        # travel is null (not measured from here). In the replay, after
        # 0.83 m forward, "front_left" ran on a line 0.59 m to the side of
        # the strip the LiDAR had checked.
        MAX_CORRIDOR_OFFSET_M = 0.15
        options = []
        for dname, dbear in self._SCAN_BEARINGS:
            dd = dirs.get(dname) or {}
            t = dd.get("provisional_travel_m")
            if not isinstance(t, (int, float)):
                continue
            # Map angle of this scan direction (map is left-positive).
            ang = math.radians(sh - dbear)
            ux, uy = math.cos(ang), math.sin(ang)
            along = dx * ux + dy * uy
            lateral = abs(dx * uy - dy * ux)
            if lateral <= MAX_CORRIDOR_OFFSET_M:
                here = round(max(0.0, t - max(0.0, along)), 2)
            else:
                here = None
            rel = ((dbear - cw + 180.0) % 360.0) - 180.0   # + = clockwise = RIGHT
            if abs(rel) < 7.5:
                turn = "none (facing it)"
            else:
                turn = f"{'RIGHT' if rel > 0 else 'LEFT'} {int(round(abs(rel) / 15.0) * 15)}"
            options.append({
                "direction": dname,
                "travel_m_from_here": here,
                "offset_from_measured_strip_m": round(lateral, 2),
                "nearest_obstacle_m": dd.get("nearest_obstacle_m"),
                "turn_to_face": turn,
            })
        if options:
            options.sort(key=lambda o: -(o["travel_m_from_here"]
                                         if o["travel_m_from_here"] is not None else -1.0))
            out["directions_from_here"] = options
            known = [o["travel_m_from_here"] for o in options
                     if o["travel_m_from_here"] is not None]
            out["boxed_in"] = bool(known) and max(known) < 0.25 and moved < 0.05
            out["needs_new_scan"] = not known or max(known) < 0.25

        # The direction being faced uses the same offset rule.
        if off <= 15.0:
            faced = next((o for o in options if o["direction"] == name), None)
            if faced is not None:
                out["estimated_travel_left_m"] = faced["travel_m_from_here"]
        return out

    RESCAN_AFTER_M = 3.5        # AEGIS_REUSE_SCAN_V1: dead reckoning drifts (was 2.5)
    RESCAN_AFTER_DRIVEN_M = 5.0  # total path length since the scan (was 4.0)
    REUSE_SHOW_OPTIONS = 6

    def _since_scan_from_points(self, dx, dy, sh, moved, turned):
        """AEGIS_REUSE_SCAN_V1: free travel from the current pose, every
        15 degrees, measured in the last scan's point cloud.

        A scan is only needed again after RESCAN_AFTER_M of driving, or
        when the old points show no way out after the rover has moved
        (a new view may reveal one).
        """
        import math
        from rover.lidar_corridor import travel_from_pose

        # Displacement in the scan's frame (map: +X front, +Y left).
        r = math.radians(sh)
        fwd = dx * math.cos(r) + dy * math.sin(r)
        left = -dx * math.sin(r) + dy * math.cos(r)
        rows = travel_from_pose(self.latest_scan_npz, fwd, left, turned)

        options = []
        for row in rows:
            t = row["provisional_travel_m"]
            if t is None:
                # Nothing measured that way: open space if floor was seen.
                # Nothing within 6 m: open space if floor was seen.
                t = _motion.MAX_MOVE_DISTANCE_M if row["floor_bins_observed"] >= 3 else None
            if t is not None:
                t = round(min(t, _motion.MAX_MOVE_DISTANCE_M), 2)
            b = row["bearing_deg"]
            turn = ("none (facing it)" if b == 0
                    else f"RIGHT {b}" if b <= 180 else f"LEFT {360 - b}")
            options.append({
                "turn_to_face": turn,
                "travel_m_from_here": t,
                "nearest_obstacle_m": row["nearest_obstacle_m"],
                "_turn": min(b, 360 - b),
            })

        # Do not go back the way we came: directions within 45 degrees of
        # the line back to the scan position rank last (run 3 replays
        # turned 180 degrees to drive back down the cleared path).
        back_bearing = None
        if moved >= 0.5:
            back_left = math.degrees(math.atan2(-dy, -dx)) - self.navigation_map.heading_deg
            back_bearing = (-back_left) % 360.0
        for o, row in zip(options, rows):
            leads_back = False
            if back_bearing is not None:
                diff = abs((row["bearing_deg"] - back_bearing + 180.0) % 360.0 - 180.0)
                leads_back = diff <= 45.0
            o["_back"] = leads_back
            if leads_back:
                o["leads_back_where_you_came_from"] = True

        ahead = options[0]
        known = [o for o in options if o["travel_m_from_here"] is not None]

        def rank(o):
            t = o["travel_m_from_here"]
            group = 0 if (t >= 0.25 and not o["_back"]) else 1 if t >= 0.25 else 2
            # A 90-degree turn costs 0.25 m: prefer the smaller turn
            # when two openings are about the same.
            return (group, -(t - 0.25 * o["_turn"] / 90.0))

        known.sort(key=rank)
        best = max((o["travel_m_from_here"] for o in known), default=0.0)
        best_new = max((o["travel_m_from_here"] for o in known if not o["_back"]),
                       default=0.0)
        shown = known[: self.REUSE_SHOW_OPTIONS]
        for o in options:
            o.pop("_turn", None)
            o.pop("_back", None)

        out = {
            "source": "last scan's 3D points, re-measured from the rover's "
                      "current position (every 15 degrees)",
            "moved_m": round(moved, 2),
            "turned_left_deg": round(turned, 1),
            "estimated_travel_left_m": ahead["travel_m_from_here"],
            "directions_from_here": shown,
            "best_direction": (
                f"{shown[0]['turn_to_face']} -> {shown[0]['travel_m_from_here']} m"
                if shown else None
            ),
        }
        out["boxed_in"] = best < 0.25 and moved < 0.3
        # Scan where it pays: far from the last scan, or at a new spot
        # where the old points show no way forward (only back).
        driven = getattr(self, "driven_since_scan_m", 0.0)
        out["driven_since_scan_m"] = round(driven, 2)
        out["needs_new_scan"] = (
            moved >= self.RESCAN_AFTER_M
            or driven >= self.RESCAN_AFTER_DRIVEN_M
            or (best_new < 0.25 and moved >= 0.3)
        )
        return out

    # AEGIS_DECISION_LOG_V1
    def _log(self, event, **fields):
        """Append one event to luna_decisions.jsonl. Never raises."""
        if not self.decision_log_path:
            return
        try:
            rec = {
                "t": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "cycle": self.decision_cycle,
                "event": event,
            }
            rec.update(fields)
            with open(self.decision_log_path, "a") as f:
                f.write(json.dumps(rec, default=str) + "\n")
        except Exception as exc:
            print("[AI] Decision log write failed:", str(exc)[:120])

    def _log_snapshot(self, navigation_context):
        """The numbers Luna was given this cycle, compactly."""
        nav = navigation_context.get("navigation_state", {}) or {}
        dirs = self.latest_corridor_directions or {}
        return {
            "pose": (navigation_context.get("navigation_map") or {}).get("pose"),
            "since_last_scan": nav.get("since_last_scan"),
            "ultrasonic": (navigation_context.get("sensor_summary") or {}).get("ultrasonic"),
            "scan_travel_m": {
                k: (v or {}).get("provisional_travel_m") for k, v in dirs.items()
            } or None,
            "idle_cycles": nav.get("idle_cycles"),
            "idle_nudge": "idle_recovery" in navigation_context,
        }

    def _request_model_action(self):
        """
        Ask the current navigation model for the next tool action.

        Keeping the model request in one place will make it easier
        to replace the cloud model with a local model later.
        """

        available_tools = [
            tool for tool in Autopilot.aegis_tools
            if (
                (ENABLE_LIDAR_QUERY_TOOL or tool["function"]["name"] != "query_lidar_geometry")
                and (ENABLE_AUTONOMOUS_MOVEMENT or tool["function"]["name"] != "move_rover")
            )
        ]

        return self.client.chat.completions.create(
            model=self.model_name,
            messages=self.memory,
            tools=available_tools,
            tool_choice="required",
            parallel_tool_calls=False,
            reasoning_effort="none"
        )


    def decide_actions(self, telemetry, scanner, ugv_cam, dump_folder, get_current_telemetry):

        """
        Ask GPT what to do.
        If GPT requests a LiDAR scan, perform the scan,
        summarize it, send the result back to GPT,
        then ask GPT again.
        """

        self.navigation_map_file = os.path.join(
            dump_folder,
            "navigation_map_latest.png"
        )
        self.decision_log_path = os.path.join(
            dump_folder,
            "luna_decisions.jsonl"
        )
        self.decision_cycle += 1

        # AEGIS_IDLE_RECOVERY_V1
        # idle_cycles = decision cycles since the last completed
        # MOVE/TURN (reset in add_tool_result).
        state = self.navigation_state
        now = time.time()
        hold_until = state.get("idle_hold_until")

        if hold_until is not None:
            if now < hold_until:
                # No model call and no scan while holding. UART's
                # loop already sleeps 3 s between cycles.
                self.decision_cycle -= 1   # not a real decision cycle
                return []

            print(
                "[AI] Idle hold finished. One fresh scan is "
                "allowed; trying again."
            )
            state["idle_hold_until"] = None
            state["idle_cycles"] = 0
            state["scans_since_motion"] = 0

        state["idle_cycles"] = state.get("idle_cycles", 0) + 1

        if state["idle_cycles"] > IDLE_HOLD_CYCLES:
            print(
                f"[AI] {IDLE_HOLD_CYCLES} cycles without a completed "
                f"MOVE or TURN. Holding {IDLE_HOLD_S:.0f} s before "
                "asking Luna again."
            )
            state["idle_hold_until"] = now + IDLE_HOLD_S
            self._log("idle_hold", seconds=IDLE_HOLD_S)
            return []

        navigation_context = (
            self._build_navigation_context(
                telemetry
            )
        )

        if state["idle_cycles"] > IDLE_NUDGE_CYCLES:
            navigation_context["idle_recovery"] = {
                "cycles_without_motion": state["idle_cycles"] - 1,
                "instruction": (
                    "AEGIS has stayed in the same place for several "
                    "decisions. Another scan from this pose will show "
                    "the same geometry. If no forward MOVE is "
                    "supported, choose an in-place TURN of 30 degrees "
                    "toward the direction with the largest measured "
                    "distance, so the next decision sees new geometry. "
                    "Use no_op only for a credible close hazard, such "
                    "as a person or an ultrasonic reading under the "
                    "stop distance."
                )
            }

        self.update_memory({
            "role": "user",
            "content": json.dumps(
                navigation_context
            )
        })
        self._log("cycle", **self._log_snapshot(navigation_context))

        MAX_TOOL_STEPS = 10
        no_op_reconsiderations = 0

        # AEGIS_SCAN_BUDGET_V1
        # An offline replay produced ten scan requests in one decision
        # cycle (~80 s each). Allow one full scan per cycle; further
        # requests get an explicit answer telling Luna to use it.
        MAX_SCANS_PER_CYCLE = 1
        scans_this_cycle = 0

        for step in range(MAX_TOOL_STEPS):

            response = self._request_model_action()

            message = response.choices[0].message

            self.update_memory(message)

            if message.content:
                print(message.content)

            for _c in (message.tool_calls or []):
                try:
                    _args = json.loads(_c.function.arguments or "{}")
                except (ValueError, TypeError):
                    _args = {"raw": str(_c.function.arguments)}
                self._log(
                    "tool_call",
                    tool=_c.function.name,
                    args=_args,
                    call_id=_c.id,
                    luna_text=message.content,
                    step=step,
                )

            if not message.tool_calls:
                self._log("no_tool_call", luna_text=message.content)
                return []

            for call in message.tool_calls:

                name = call.function.name

                # AEGIS GEMMA LIVE SHADOW HOOK V1
                # Prediction and logging only; never executes movement.
                if name in ("move_rover", "no_op"):
                    try:
                        from rover.local_ai import submit_shadow

                        latest = get_current_telemetry()
                        if not isinstance(latest, dict):
                            latest = telemetry

                        shadow_context = (
                            self._build_navigation_context(latest)
                        )

                        try:
                            luna_args = json.loads(
                                call.function.arguments or "{}"
                            )
                        except (ValueError, TypeError):
                            luna_args = {
                                "raw": str(call.function.arguments)
                            }

                        submit_shadow(
                            dump_folder,
                            shadow_context,
                            {
                                "tool": name,
                                "arguments": luna_args
                            }
                        )
                    except Exception as exc:
                        print(
                            "[GEMMA SHADOW] Observer skipped:",
                            str(exc)[:200]
                        )

                print(
                    f"[AI] GPT requested tool: {name} "
                    f"(id: {call.id})"
                )
                    # ==========================================
                    # LIDAR
                    # ==========================================

                if name == "scan_environment":

                    last_scan = state.get("last_lidar_time")
                    scan_is_stale = (
                        last_scan is None
                        or time.time() - last_scan > SCAN_REFRESH_AFTER_S
                    )
                    pose_already_scanned = (
                        state.get("scans_since_motion", 0)
                        >= MAX_SCANS_PER_POSE
                        and not scan_is_stale
                    )

                    # AEGIS_REUSE_SCAN_V1: scan only when it is needed.
                    reuse = (
                        self._since_last_scan()
                        if getattr(self, "latest_scan_npz", None) else None
                    )
                    if (
                        reuse
                        and "source" in reuse
                        and not reuse.get("needs_new_scan")
                        and not scan_is_stale
                    ):
                        print("[AI] Scan refused: the last scan still covers "
                              f"this area (best: {reuse.get('best_direction')}).")
                        self._log("scan_refused", call_id=call.id,
                                  reason="not_needed",
                                  best=reuse.get("best_direction"))
                        self.update_memory({
                            "role": "tool",
                            "tool_call_id": call.id,
                            "content": json.dumps({
                                "status": "scan_not_needed",
                                "reason": (
                                    "The last 360-degree scan still covers "
                                    "this area; since_last_scan has "
                                    "re-measured every direction from where "
                                    "the rover is now."
                                ),
                                "best_direction": reuse.get("best_direction"),
                                "boxed_in": reuse.get("boxed_in"),
                                "next_action": (
                                    "no_op: a person must move the rover."
                                    if reuse.get("boxed_in") else
                                    "Turn to face best_direction (fewest "
                                    "TURNs, same way), then MOVE its "
                                    "travel_m_from_here."
                                ),
                            })
                        })
                        continue

                    if (
                        scans_this_cycle >= MAX_SCANS_PER_CYCLE
                        or pose_already_scanned
                    ):
                        print(
                            "[AI] Scan refused: this pose was already "
                            "scanned. Reuse the latest scan."
                        )
                        self._log("scan_refused", call_id=call.id)
                        self.update_memory({
                            "role": "tool",
                            "tool_call_id": call.id,
                            "content": json.dumps({
                                "status": "scan_budget_reached",
                                "reason": (
                                    "A full LiDAR scan was already taken "
                                    "from this pose and AEGIS has not "
                                    "moved since. Another scan would "
                                    "return the same geometry."
                                ),
                                "next_action": (
                                    "Decide from the LATEST COMPLETED "
                                    "LIDAR OBSERVATION already in memory: "
                                    "choose move_rover (a supported MOVE, or "
                                    "a TURN toward the most open measured "
                                    "direction) or no_op."
                                )
                            })
                        })
                        continue

                    # AEGIS_SCAN_BUDGET_V2: count only scans that
                    # really ran. A post-turn deferral is not a scan.
                    scanned = self._handle_lidar_scan(
                        call=call,
                        scanner=scanner,
                        ugv_cam=ugv_cam,
                        dump_folder=dump_folder,
                        get_current_telemetry=get_current_telemetry
                    )

                    self._log(
                        "scan_done" if scanned else "scan_postponed",
                        call_id=call.id,
                        scan_travel_m={
                            k: (v or {}).get("provisional_travel_m")
                            for k, v in (self.latest_corridor_directions or {}).items()
                        } if scanned else None,
                    )

                    if scanned:
                        self.navigation_state["last_turn_dir"] = None
                        self.navigation_state["turn_blocked"] = None
                        scans_this_cycle += 1
                        state["scans_since_motion"] = (
                            state.get("scans_since_motion", 0) + 1
                        )

                    continue


                    # ==========================================
                    # LIDAR GEOMETRY QUERY
                    # ==========================================

                elif name == "query_lidar_geometry":

                    self._handle_lidar_geometry_query(
                        call
                    )

                    continue

                    # ==========================================
                    # CAMERA
                    # ==========================================
                
                elif name == "capture_camera":

                    self._handle_camera_capture(
                        call=call,
                        ugv_cam=ugv_cam,
                        dump_folder=dump_folder
                    )

                    continue

                    # ==========================================
                    # MOVE
                    # ==========================================
                elif name == "move_rover":

                    refusal = self._turn_guard(call, state)
                    if refusal is not None:
                        print(f"[AI] TURN refused: {refusal['status']}")
                        self._log("turn_refused", call_id=call.id,
                                  status=refusal["status"])
                        self.update_memory({
                            "role": "tool",
                            "tool_call_id": call.id,
                            "content": json.dumps(refusal),
                        })
                        continue

                    print(
                        "[AI] GPT requested rover movement"
                        "sending movement to UART"
                    )
                    
                    return [call]

                    # ==========================================
                    # NO-OP
                    # ==========================================

                elif name == "no_op":

                    if no_op_reconsiderations < 1:

                        no_op_reconsiderations += 1

                        print(
                            "[AI] Luna requested no-op. "
                            "Reconsidering available LiDAR routes once."
                        )
                        self._log("no_op_reconsider", call_id=call.id)

                        self.update_memory({
                            "role": "tool",
                            "tool_call_id": call.id,
                            "content": json.dumps({
                                "status": "reconsider_navigation",
                                "reason": (
                                    "Before remaining stationary, evaluate "
                                    "the existing numerical 360-degree "
                                    "LiDAR geometry again. Distinguish "
                                    "straight FRONT measurements from "
                                    "diagonal FRONT_LEFT and FRONT_RIGHT. "
                                    "A diagonal obstacle does not "
                                    "automatically block straight travel."
                                ),
                                "next_action": (
                                    "Apply the DECISION PROCEDURE: if "
                                    "estimated_travel_left_m (or front "
                                    "provisional_travel_m) is 0.25 m or "
                                    "more, MOVE forward that distance_m. "
                                    "Otherwise do the turn_to_face of the "
                                    "first useful entry in "
                                    "since_last_scan.directions_from_here. "
                                    "If boxed_in, follow rule 6. no_op "
                                    "only for a person in the way or "
                                    "rule 6."
                                )
                            })
                        })

                        continue

                    print(
                        "[AI] Luna reconsidered navigation "
                        "but no supported movement was selected."
                    )

                    return [call]

                    # ==========================================
                    # UNKNOWN TOOL
                    # ==========================================  

                else:
                    self._handle_unknown_tool(
                        call=call,
                        name=name
                    )

        print(
            "[AI] GPT did not request any actionable tools. "
            "Remaining stationary and waiting for new telemetry."
        )

        return []


    def add_tool_result(self, tool_call_id, result, send_to_memory=True, record=True):
        """record: update the map/state from the movement result.
        send_to_memory: add the tool message for Luna (AEGIS_TURN_THEN_MOVE_V1
        records the turn first without a message, then sends one combined
        TURN+MOVE result for the same tool call)."""

        # AEGIS_DECISION_LOG_V1
        if isinstance(result, dict) and record:
            self._log(
                "result",
                call_id=tool_call_id,
                status=result.get("status"),
                command=result.get("command"),
                movement_duration_s=result.get("movement_duration_s"),
                actual_turn_degrees=result.get("actual_turn_degrees"),
                stopped_by=result.get("stopped_by"),
                reason=result.get("reason"),
            )

        # AEGIS_TURN_AWAY_V1: remember a TURN stopped by an ultrasonic
        # and tell Luna the way out. Any status: a turn blocked at the
        # start is "failed" with ~0 degrees.
        if (record and isinstance(result, dict)
                and isinstance(result.get("command"), dict)
                and result["command"].get("op") == "TURN"):
            td = str(result["command"].get("turn_dir") or "").upper()
            side = result.get("blocked_side")
            if side:
                other = "RIGHT" if td == "LEFT" else "LEFT"
                if side == "FRONT":
                    hint = ("Something is under 20 cm in front. Back up "
                            "first: MOVE spd=-1 distance_m=0.3, then turn.")
                elif side == "REAR":
                    hint = (f"Something is close behind. TURN {other} "
                            "instead, or MOVE forward if the faced "
                            "direction has 0.25 m or more of travel.")
                else:
                    hint = (f"The {side} side is too close to turn {td}. "
                            f"TURN {other} instead (away from it); if "
                            f"{other} has no free space, back up first: "
                            "MOVE spd=-1 distance_m=0.3.")
                result["next_action"] = hint
                self.navigation_state["turn_blocked"] = {
                    "turn_dir": td, "side": side, "next_action": hint}
            else:
                self.navigation_state["turn_blocked"] = None

        # ------------------------------------------
        # RECORD COMPLETED MOVEMENT
        # ------------------------------------------

        if (
            record
            and isinstance(result, dict)
            and result.get("status") in ("completed", "partial")
            and isinstance(result.get("command"), dict)
        ):
            command = result["command"]

            movement_record = {
                "op": command.get("op"),
                "spd": command.get("spd"),
                "turn_dir": command.get("turn_dir"),
                "requested_turn_degrees": command.get("turn_degrees"),
                "actual_turn_degrees": result.get("actual_turn_degrees"),
                "duration_s": result.get("movement_duration_s")
            }

            op = command.get("op")

            # AEGIS_IDLE_RECOVERY_V1: the rover really moved.
            if op in ("MOVE", "TURN"):
                self.navigation_state["idle_cycles"] = 0
                self.navigation_state["scans_since_motion"] = 0
                self.navigation_state["idle_hold_until"] = None

            if op == "MOVE":
                self.navigation_state["last_turn_dir"] = None
                self.navigation_state["turn_blocked"] = None
                _x0, _y0 = self.navigation_map.x_m, self.navigation_map.y_m
                self.navigation_map.apply_move(
                    duration_s=result.get("movement_duration_s"),
                    spd=command.get("spd", 0.0)
                )
                # AEGIS_REUSE_SCAN_V1: path length since the scan (drift).
                import math as _m
                self.driven_since_scan_m = getattr(self, "driven_since_scan_m", 0.0) + _m.hypot(
                    self.navigation_map.x_m - _x0, self.navigation_map.y_m - _y0)

            elif op == "TURN":
                actual_turn_deg = result.get(
                    "actual_turn_degrees"
                )

                # Normal IMU-controlled turns use the measured angle.
                # The requested angle is used only if no measured angle
                # exists, such as the old timed fallback mode.
                if actual_turn_deg is None:
                    actual_turn_deg = command.get(
                        "turn_degrees"
                    )

                self.navigation_map.apply_turn(
                    turn_dir=command.get("turn_dir"),
                    turn_degrees=actual_turn_deg
                )

                # AEGIS_NO_SCAN_DEFER_V1: never defer the scan after a
                # TURN. Deferring it made Luna turn LEFT/RIGHT in place
                # on stale geometry (run 20261214_130234).
                self.navigation_state[
                    "defer_next_scan_after_turn"
                ] = False
                # AEGIS_TURN_AWAY_V1: after a sensor-blocked turn the
                # opposite turn is the way out, so don't refuse it.
                self.navigation_state["last_turn_dir"] = (
                    None if result.get("blocked_side")
                    else command.get("turn_dir"))

            if self.navigation_map_file:

                self.navigation_map.render_map_png(
                    self.navigation_map_file
                )
                
            self.navigation_state["recent_movements"].append(
                movement_record
            )

            # Only keep the most recent 20 movements
            self.navigation_state["recent_movements"] = (
                self.navigation_state["recent_movements"][-20:]
            )


        # ------------------------------------------
        # SEND TOOL RESULT TO GPT MEMORY
        # ------------------------------------------

        if not send_to_memory:
            return

        self.update_memory({
            "role": "tool",
            "tool_call_id": tool_call_id,
            "content": json.dumps(result)
        })

    def update_memory(self, msg):
        
        """
        Add a message and safely trim old memory without
        separating tool calls from their tool responses.
        """

        self.memory.append(msg)

        while len(self.memory) > self.memory_depth:

            if len(self.memory) <= 1:
                break

            # AEGIS_KEEP_LATEST_SCAN_V1
            # Never trim the latest LiDAR observation: it is Luna's only
            # spatial memory, and dropping it after ~50 messages made Luna
            # ask for another 80 s scan. Trim the next-oldest entry instead.
            protected = getattr(
                self, "latest_lidar_evidence_message", None
            )
            idx = 1
            if protected is not None and self.memory[1] is protected:
                if len(self.memory) <= 2:
                    break
                idx = 2

            oldest = self.memory[idx]

            # Get role whether this is a normal dict
            # or an OpenAI message object
            if isinstance(oldest, dict):
                role = oldest.get("role")
                tool_calls = oldest.get("tool_calls")
            else:
                role = getattr(oldest, "role", None)
                tool_calls = getattr(oldest, "tool_calls", None)

            # If removing an assistant tool call,
            # also remove its matching tool response(s)
            if role == "assistant" and tool_calls:

                tool_ids = {
                    call.id for call in tool_calls
                }

                self.memory.pop(idx)

                while len(self.memory) > idx:

                    next_msg = self.memory[idx]

                    if isinstance(next_msg, dict):
                        next_role = next_msg.get("role")
                        next_tool_id = next_msg.get(
                            "tool_call_id"
                        )
                    else:
                        next_role = getattr(
                            next_msg,
                            "role",
                            None
                        )
                        next_tool_id = getattr(
                            next_msg,
                            "tool_call_id",
                            None
                        )

                    if (
                        next_role == "tool"
                        and next_tool_id in tool_ids
                    ):
                        self.memory.pop(idx)
                    else:
                        break

            else:
                self.memory.pop(idx)