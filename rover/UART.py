# Raspberry Pi to Arduino Communication Driver
# AEGIS Senior Design, Created on 5/23/2025
# Designed for Arduino MEGA 2560 rev3 and R.Pi 5
# Uses RP1 chip's uart2 on GPIO4/5 (pins 7/29 (TX/RX))

from serial import Serial
from threading import Thread
import os
import time
import json
import math


from utils import serial_utils      # UGV_BAUDRATE
from utils import file_utils        # make_telemetry_JSON(), update_telemetry_JSON(), TRIPS_FOLDER
from utils import rover_motion as _motion  # AEGIS_MOTION_CALIBRATION_V1: cruise speed, m/s
from utils.led_utils import *       # map_ultrasonic_to_pixel()
from utils import pin_utils as pins
from rover import controller
from rover import camera            # ugv_cam
from lidar import scan

INPUT_BUFFER_SECONDS = 0.1

LLM_DRIVE_ENABLED = True      # If True, disables manual control for LLM autopilot

LEFT_TURN_SPEED = 0.90   # AEGIS_FASTER_TURNS_V1: was 0.72 (measured only 4-6 deg/s)
RIGHT_TURN_SPEED = 0.88  # AEGIS_FASTER_TURNS_V1: was 0.70

LEFT_SECONDS_PER_15_DEG = 0.50
RIGHT_SECONDS_PER_15_DEG = 3.5 / 6.0   # ~= 0.5833

emergency_stop = False
autopilot_shutdown = False

tripping: bool = False
scanner = scan.Scanner()
manual_photo_camera = None
#ugv_cam = camera.Camera()

def get_cpu_util() -> float:
    """
    Helper function to capture last second of CPU utilization by comparing
    jiffies. I swear, look it up.
    Returns:
        util (float): The CPU utilization percentage since the last call.
    """
    with open(file='/proc/stat') as f:
        line: str | None = next((ln for ln in f if ln.startswith('cpu ')), None)
    if not line: return 0.0

    # Kernel Clock Ticks: user, nice, system, idle, iowait, irq, softirq, steal
    vals: list[float] = list(map(float, line.split()[1:9]))
    idle_all: float = vals[3] + vals[4]
    total: float = sum(vals)

    prev = getattr(get_cpu_util, "_prev", None)
    get_cpu_util._prev = (total, idle_all)                      #type: ignore
    if not prev: return 0.0

    dt_total = total - prev[0]
    if dt_total <= 0: return 0.0

    util = (dt_total - (idle_all - prev[1])) / dt_total
    return round(util * 100, 2)

def open_serial_connection() -> Serial:
    """
    Configures and opens a serial connection on UART2 (ttyAMA2) (GPIO 4/5).

    Returns:
        s (Serial): The configured and open serial port.
    """
    
    s = Serial()		    # Create serial connection
    s.port = pins.ARDUINO_PORT	# UART port on GPIO 4 and 5
    s.baudrate = serial_utils.UGV_BAUDRATE
    s.bytesize = 8			# 8 bits per byte
    s.parity = 'N'			# No parity bit
    s.stopbits = 1			# One stop bit per byte
    s.timeout = None		# Wait forever if necessary
    s.exclusive = True      # Restrict cross-module access

    # Open configured serial connection and allow time for connection to form
    s.open()
    time.sleep(0.05)
    print(f"[INI] UART.py: UGV serial port opened at {s.name}.")
    return s

    
# AEGIS_TELEMETRY_IN_MEMORY_V1: the safety loops read the newest frame from
# memory. Before, every frame re-read and re-wrote the whole trip JSON (583 KB
# after 4 min) and every safety check re-read it, so frames fell > 1 s behind
# and 4 of 5 MOVEs in the Dec 14 13:48 run stopped on "stale telemetry".
# The trip JSON still gets every frame, written in batches once a second.
import threading as _threading
_TEL_LOCK = _threading.Lock()
_LATEST_TEL = None
_TEL_PENDING = []
TELEMETRY_FILE_FLUSH_S = 1.0


def latest_telemetry_in_memory():
    """Newest decoded Mega frame (with _rx_monotonic_s), or None."""
    with _TEL_LOCK:
        return _LATEST_TEL


def _telemetry_file_writer(trip_json, keep_running):
    """Append buffered frames to the trip JSON about once a second."""
    global _TEL_PENDING
    while True:
        alive = keep_running()
        time.sleep(TELEMETRY_FILE_FLUSH_S)
        with _TEL_LOCK:
            frames, _TEL_PENDING = _TEL_PENDING, []
        if frames:
            try:
                file_utils.append_telemetry_batch(trip_json, frames)
            except Exception as exc:
                print(f"[ERR] UART.py: telemetry file write failed: {exc!r}")
        if not alive:
            return


def listen_to_UGV(serial_conn: Serial, trip_json : str, dump_folder: str, controller_thread : Thread, ugv_cam) -> None:
    """
    Captures telemetry data from the Arduino and writes it to the trip's 
    telemetry JSON file. If the data is malformed, skips the frame.

    Args:
        serial_conn (Serial): The serial connection between the Arduino and the
            Raspberry Pi.
        start_time (str): The timestamp representing the start of the current 
            trip.
        dump_folder (str): The path to the telemetry JSON file's folder.
    """

    global _LATEST_TEL
    Thread(target=_telemetry_file_writer,
           args=[trip_json, controller_thread.is_alive],
           daemon=True).start()

    while controller_thread.is_alive():

        set_pixel(ARD_ADDR, PX_WHITE) # MIGHT BE TOO QUICK TO OBSERVE

        ugv_data: bytes = serial_conn.read_until(expected=b'\n')
            
        try:
            tel_dict = process_telemetry(ugv_data, ugv_cam)
            tel_dict["_rx_monotonic_s"] = time.monotonic()

            # AEGIS_TELEMETRY_IN_MEMORY_V1
            with _TEL_LOCK:
                _LATEST_TEL = tel_dict
                _TEL_PENDING.append(tel_dict)

        except RuntimeError:
            print("[ERR] UART.py: INVALID ARDUINO TELEMETRY (BADLEN)\n")
            print(f"[DEBUG] Raw Arduino frame: {ugv_data!r}")
        
        set_pixel(ARD_ADDR, PX_OFF) # MIGHT BE TOO QUICK TO OBSERVE
   
def process_telemetry(data: bytes, ugv_cam=None) -> dict:
    """
    Converts the bytestream from the Arduino into key-value pairs inside of a 
    telemetry dictionary. This is terrible and I'm sorry.

    Args:
        data (bytes): The unprocessed telemetry byte array from the Arduino.
        ugv_cam: The camera object for the UGV.
    Returns:
        telemetry (dict): The dictionary of telemetry key-value pairs.
    Raises:
        RuntimeError: If the Arduino's byte array does not contain the correct
            number of elements.
    """

    try:
        t_str: str = data.decode('utf-8')

    except UnicodeDecodeError as e:
        print("[ERR] UART.py: UTF8 Decode Error\n")
        print(e)
        t_str: str = ''

    ard_vals: list[str] = t_str.split('|')
    del ard_vals[-1]    # Pesky CRLF ending
    
    val_prefixes: list[str] = [
        "TIME=", 
        "LFV=", "LFA=", "LFR=", "LMV=", "LMA=", "LMR=", "LRV=", "LRA=", "LRR=",
        "RFV=", "RFA=", "RFR=", "RMV=", "RMA=", "RMR=", "RRV=", "RRA=", "RRR=",
        "USLI=", "USLF=", "USCT=", "USRT=", "USRR=",
        "R=", "P=", "Y=", "AX=", "AY=", "AZ=",
        "TEMP=", "RHUM=", "LVIS=", "LINF=",
        "BV=", "BA=", "BPCT="
    ]

    if len(ard_vals) != len(val_prefixes):
        raise RuntimeError

    ard_up_s = float(ard_vals[ 0].replace(val_prefixes[ 0], ''))

    mot_lf_v = float(ard_vals[ 1].replace(val_prefixes[ 1], ''))
    mot_lf_a = float(ard_vals[ 2].replace(val_prefixes[ 2], ''))
    mot_lf_r = float(ard_vals[ 3].replace(val_prefixes[ 3], ''))
    map_mot_current_to_pixel(LF_ADDR, mot_lf_a)
    mot_lm_v = float(ard_vals[ 4].replace(val_prefixes[ 4], ''))
    mot_lm_a = float(ard_vals[ 5].replace(val_prefixes[ 5], ''))
    mot_lm_r = float(ard_vals[ 6].replace(val_prefixes[ 6], ''))
    map_mot_current_to_pixel(LM_ADDR, mot_lf_a)
    mot_lr_v = float(ard_vals[ 7].replace(val_prefixes[ 7], ''))
    mot_lr_a = float(ard_vals[ 8].replace(val_prefixes[ 8], ''))
    mot_lr_r = float(ard_vals[ 9].replace(val_prefixes[ 9], ''))
    map_mot_current_to_pixel(LR_ADDR, mot_lf_a)
    mot_rf_v = float(ard_vals[10].replace(val_prefixes[10], ''))
    mot_rf_a = float(ard_vals[11].replace(val_prefixes[11], ''))
    mot_rf_r = float(ard_vals[12].replace(val_prefixes[12], ''))
    map_mot_current_to_pixel(RF_ADDR, mot_lf_a)
    mot_rm_v = float(ard_vals[13].replace(val_prefixes[13], ''))
    mot_rm_a = float(ard_vals[14].replace(val_prefixes[14], ''))
    mot_rm_r = float(ard_vals[15].replace(val_prefixes[15], ''))
    map_mot_current_to_pixel(RM_ADDR, mot_lf_a)
    mot_rr_v = float(ard_vals[16].replace(val_prefixes[16], ''))
    mot_rr_a = float(ard_vals[17].replace(val_prefixes[17], ''))
    mot_rr_r = float(ard_vals[18].replace(val_prefixes[18], ''))
    map_mot_current_to_pixel(RR_ADDR, mot_lf_a)
    rpm_avg: float = (mot_lf_r+mot_lm_r+mot_lr_r+mot_rf_r+mot_rm_r+mot_rr_r) / 6
    map_rpm_to_pixel(RPM_ADDR, rpm=rpm_avg)

    us_li_cm = float(ard_vals[19].replace(val_prefixes[19], ''))
    us_lf_cm = float(ard_vals[20].replace(val_prefixes[20], ''))
    us_ct_cm = float(ard_vals[21].replace(val_prefixes[21], ''))
    us_rt_cm = float(ard_vals[22].replace(val_prefixes[22], ''))
    us_rr_cm = float(ard_vals[23].replace(val_prefixes[23], ''))
    map_ultrasonic_to_pixel(
        USFT_ADDR, min(us_lf_cm, us_ct_cm, us_rt_cm)
    )
    map_ultrasonic_to_pixel(USRR_ADDR, us_rr_cm)
    map_ultrasonic_to_pixel(USLI_ADDR, us_li_cm)

    imu_roll_deg  = float(ard_vals[24].replace(val_prefixes[24], ''))
    imu_pitch_deg = float(ard_vals[25].replace(val_prefixes[25], ''))
    imu_yaw_deg   = float(ard_vals[26].replace(val_prefixes[26], ''))
    imu_ax_mps2   = float(ard_vals[27].replace(val_prefixes[27], ''))
    imu_ay_mps2   = float(ard_vals[28].replace(val_prefixes[28], ''))
    imu_az_mps2   = float(ard_vals[29].replace(val_prefixes[29], ''))

    ambient_temp_c = float(ard_vals[30].replace(val_prefixes[30], ''))
    relative_hum_pct = float(ard_vals[31].replace(val_prefixes[31], ''))
    visible_light_l  = float(ard_vals[32].replace(val_prefixes[32], ''))
    infrared_light_l = float(ard_vals[33].replace(val_prefixes[33], ''))

    batt_v = float(ard_vals[34].replace(val_prefixes[34], ''))
    batt_a = float(ard_vals[35].replace(val_prefixes[35], ''))
    batt_pct = float(ard_vals[36].replace(val_prefixes[36], ''))

    # TODO: Remove test override once real battery telemetry is validated.
    # Temporary fixed values used during autopilot development.
    batt_v = 16.2
    batt_a = 0.5
    batt_pct = 80.0
    
    map_batt_to_pixel(BAT_ADDR, batt_pct) # Pass as val from 0 to 100.0

    # POPULATE RASPBERRY PI TELEMETRY
    cpu_util_pct: float = get_cpu_util()
    adc_vals: list[str] = os.popen('vcgencmd pmic_read_adc').read().split()
    fmt = lambda idx, pre, post: round(
        float(adc_vals[idx].replace(pre,'').replace(post,'')), 4)
    vdd_core_a: float = fmt(13, 'current(6)=', 'A')
    vdd_core_v: float = fmt(49, 'volt(24)=', 'V')

    mem: list[str] = os.popen('free').read().split()[7:9]
    mem_util_pct: float = round(100*int(mem[1])/int(mem[0]), 2)

    storage_avail_str: str = os.popen('df -h /').read().split()[10]
    if storage_avail_str.find('G') >= 0:
        storage_avail_gb = float(storage_avail_str[:-1])
    elif storage_avail_str.find('M') >= 0:
        storage_avail_gb = float(storage_avail_str[:-1]) / 1000
    else:
        storage_avail_gb = 0.0

    uptime: str = os.popen("awk '{print $1}' /proc/uptime").read(
                            ).replace('\n', '')
    uptime_s: float = round(float(uptime))

    soc_temp_c: float = float(os.popen('vcgencmd measure_temp').read()
                            .replace('temp=','').replace("'C\n", ''))

    telemetry = {
        "rpi": {
            "uptime_s":         uptime_s,
            "cpu_util_pct":     cpu_util_pct,
            "mem_util_pct":     mem_util_pct,
            "storage_avail_gb": storage_avail_gb,
            "temp_c":           soc_temp_c,
            "vdd_core_a":       vdd_core_a,
            "vdd_core_v":       vdd_core_v
        },
        "arduino": {
            "uptime_s": ard_up_s
        },
        "lidar": {
            "scanning":      scanner.is_scanning,
            "scan_pct":      scanner.scan_pct,
            "trimming":      scanner.is_trimming,
            "converting":    scanner.is_converting,
            "saving":        scanner.is_saving,
            "motor_pos_deg": scanner.motor.curr_angle
        },
        "camera": {
            "connected": (
                ugv_cam is not None and ugv_cam.connected
            ),
            "recording": (
                ugv_cam is not None and ugv_cam.recording
            ),
        },
        "motors": {
            "front_left": {
                "voltage_v": mot_lf_v, "current_a": mot_lf_a, "rpm": mot_lf_r
            },
            "mid_left": {
                "voltage_v": mot_lm_v, "current_a": mot_lm_a, "rpm": mot_lm_r
            },
            "rear_left": {
                "voltage_v": mot_lr_v, "current_a": mot_lr_a, "rpm": mot_lr_r
            },
            "front_right": {
                "voltage_v": mot_rf_v, "current_a": mot_rf_a, "rpm": mot_rf_r
            },
            "mid_right": {
                "voltage_v": mot_rm_v, "current_a": mot_rm_a, "rpm": mot_rm_r
            },
            "rear_right": {
                "voltage_v": mot_rr_v, "current_a": mot_rr_a, "rpm": mot_rr_r
            }
        },
        "ultrasonics": {
            "lidar_cm": us_li_cm,
            "left_cm": us_lf_cm,
            "center_cm": us_ct_cm,
            "right_cm": us_rt_cm,
            "rear_cm": us_rr_cm
        },
        "imu": {
            "roll_deg": imu_roll_deg,
            "pitch_deg": imu_pitch_deg,
            "yaw_deg": imu_yaw_deg,
            "accel_x_mps2": imu_ax_mps2,
            "accel_y_mps2": imu_ay_mps2,
            "accel_z_mps2": imu_az_mps2
        },
        "ugv": {
            "battery": {
                "capacity_pct": batt_pct,
                "voltage_v": batt_v,
                "current_a": batt_a
            },
            "headlights": False, 
            "ambient_temp_c": ambient_temp_c,
            "relative_hum_pct": relative_hum_pct,
            "ambient_light_l": visible_light_l,
            "ambient_infrared_l": infrared_light_l
        }
    }
    
    return telemetry

def control_UGV(serial_conn : Serial, dump_folder: str, tripping: bool) -> None:
    """
    Enables the UGV to be piloted by a controller, such as an XBOX controller.
    Reads controller input states from a background listener thread. Includes 
    measures to prevent the overflowing of the Arduino command buffer.

    Args:
        serial_conn (Serial): The serial connection between the Arduino and the
            Raspberry Pi.
    """
    listener_thread = Thread(target=controller.listen, daemon=True)
    listener_thread.start()
    time_since_last_command = time.time()
    photo_button_held = False

    while tripping:

        current_time: float = time.time()
        global emergency_stop, autopilot_shutdown

        if LLM_DRIVE_ENABLED:
            if controller.input_states['BTN_START'] and controller.input_states['BTN_SELECT']:
                print("[SAFE] Emergency stop triggered from controller.")
                emergency_stop = True
                autopilot_shutdown = True
                serial_conn.write(generate_command(op="MOVE", spd=0.0))
                tripping = False
                break
            # B button = stop motors but keep program running
            if controller.input_states['BTN_B']:
                print("[SAFE] Controller stop override.")
                emergency_stop = True
                serial_conn.write(generate_command(op="MOVE", spd=0.0))

            # A button = clear stop override
            if controller.input_states['BTN_A']:
                print("[SAFE] Controller override cleared.")
                emergency_stop = False
            time.sleep(0.05)
            continue    
        
        # AEGIS_MANUAL_PHOTO_START_X_V1
        # START + X captures one photograph per button press.
        photo_pressed = (
            bool(controller.input_states.get("BTN_START", False))
            and bool(controller.input_states.get("BTN_X", False))
        )

        if photo_pressed and not photo_button_held:

            # Stop movement before capturing the photograph.
            serial_conn.write(
                generate_command(op="MOVE", spd=0.0)
            )

            if (
                manual_photo_camera is None
                or not manual_photo_camera.connected
            ):
                print("[CAMERA] Camera unavailable.")

            else:
                print("[CAMERA] START + X: Capturing picture...")

                photo_file = manual_photo_camera.capture_image(
                    filepath=dump_folder
                )

                if photo_file:
                    print("[CAMERA] Picture saved:", photo_file)
                else:
                    print("[CAMERA] Picture capture failed.")

        photo_button_held = photo_pressed

        if (current_time - time_since_last_command) > INPUT_BUFFER_SECONDS:

            # Exactly one drive command per tick. Any combination that is not
            # a clean single input (both triggers, bumper without trigger,
            # controller disconnected) resolves to STOP instead of sending
            # nothing or sending two conflicting bytes in the same tick.
            rz = controller.input_states['BTN_RZ']
            lz = controller.input_states['BTN_Z']
            tl = controller.input_states['BTN_TL']
            tr = controller.input_states['BTN_TR']
            start = controller.input_states['BTN_START']

            drive_cmd = generate_command(op="MOVE", spd=0.0)
            if rz and not lz and not start and (tl and not tr):
                # LEFT BUMPER + RIGHT TRIGGER: spin turn left
                drive_cmd = generate_command(op="TURN", turn_dir="LEFT", spd=rz)
            elif rz and not lz and not start and (tr and not tl):
                # RIGHT BUMPER + RIGHT TRIGGER: spin turn right
                drive_cmd = generate_command(op="TURN", turn_dir="RIGHT", spd=rz)
            elif rz and not lz and not tl and not tr:
                # RIGHT TRIGGER: move forward
                drive_cmd = generate_command(op="MOVE", spd=rz)
            elif lz and not rz and not tl and not tr:
                # LEFT TRIGGER: move backward
                drive_cmd = generate_command(op="MOVE", spd=-lz)
            serial_conn.write(drive_cmd)   # type: ignore

            # if ugv_cam is not None:
            #     # START + A: start recording
            #     if (controller.input_states['BTN_START'] 
            #     and controller.input_states['BTN_A'] 
            #     and not ugv_cam.recording):
            #         video_filename = ugv_cam.my_start_recording()
            #         #sleep(0.01)
            #         #print(f"UART.py: Recording video to '{video_filename}'...")

            #     # START + B: stop recording
            #     if (controller.input_states['BTN_START'] 
            #     and controller.input_states['BTN_B'] 
            #     and ugv_cam.recording):
            #         #ugv_cam.my_stop_recording()
            #         #sleep(0.01)
            #         print(f"UART.py: Recording saved to '{video_filename}'.")   # type: ignore
                    
            # else:
            #     if ((controller.input_states['BTN_START']
            #          and controller.input_states['BTN_A']) 
            #     or  (controller.input_states['BTN_START']
            #          and controller.input_states['BTN_B'])):
            #         print("[RUN] UART.py: No camera connected!")

            # START + Y: take LiDAR scan
            if (controller.input_states['BTN_START']
            and controller.input_states['BTN_Y']):
                # The scan blocks this loop for a long time. Stop first; the
                # Mega watchdog also stops after 150 ms without commands.
                serial_conn.write(generate_command(op="MOVE", spd=0.0))  # type: ignore
                _aegis_scan_file = scanner.scan(filepath=dump_folder)

                if _aegis_scan_file:
                    try:
                        from rover.aegis_scan_package import (
                            build_scan_package
                        )

                        _aegis_package = build_scan_package(
                            _aegis_scan_file,
                            perception_files=getattr(
                                scanner, "last_visualizations", None
                            )
                        )

                        print(
                            "[LIDAR PACKAGE] Completed:",
                            _aegis_package["output_dir"]
                        )

                    except Exception as exc:
                        print(
                            "[LIDAR PACKAGE] Error:",
                            repr(exc)
                        )

            # START + RIGHT BUMPER: increase scan resolution
            if (controller.input_states['BTN_START'] 
            and controller.input_states['BTN_TR']):
                if (scanner.rings_per_cloud < 1600):
                    scanner.set_rings_per_cloud(
                        num_rings=scanner.rings_per_cloud * 2)
                    print(f"[RUN] UART.py: Increased scan resolution to "
                          f"{scanner.rings_per_cloud} rings.")
                    
            # START + LEFT BUMPER: decrease scan resolution
            if (controller.input_states['BTN_START']
            and controller.input_states['BTN_TL']):
                if (scanner.rings_per_cloud > 50):
                    scanner.set_rings_per_cloud(
                        num_rings=int(scanner.rings_per_cloud / 2))
                    print(f"[RUN] UART.py: Decreased scan resolution to "
                          f"{scanner.rings_per_cloud} rings.")
                    
            # START + SELECT: end trip
            if (controller.input_states['BTN_START']
            and controller.input_states['BTN_SELECT']
            and tripping):
                print("[RUN] UART.py: Trip terminated.")
                tripping = False # Breaks out of control loop

            time_since_last_command: float = current_time
    
def generate_command(op : str, **kwargs) -> bytes | None:
    """
    Generates instructions to be sent to the Arduino MEGA in accordance with a 
    simple one-byte command structure. MSB is op, second MSB is dir, the rest 
    encode speed from 0 to 220.4 rpm with a resolution of about 3.5 rpm.

    Args:
        op (str): The category of command to transmit. Currently either "TURN"
            or "MOVE".
        **kwargs: A series of key-value pairs that depend on the op selected.
            Currently TURN uses 'turn_dir' = 0 or 1, and both use 'spd' = 
            [-1, 1].
    Returns:
        command (bytes): A one-byte command to be sent to the Arduino.
    Raises:
        OverflowError: If the command overflows the one byte container.
    """

    # MSB is op, second MSB is dir, the rest encode speed.
    # Inputs are validated first: a NaN, a missing speed or |spd| > 1 used to
    # spill into the direction/opcode bits or raise OverflowError, which
    # returned None and made serial_conn.write(None) crash the caller.
    spd = kwargs.get("spd", 0.0)
    try:
        spd = float(spd)
    except (TypeError, ValueError):
        spd = 0.0
    if not math.isfinite(spd):
        spd = 0.0
    spd = max(-1.0, min(1.0, spd))
    speed_bits = int(abs(spd) * 63)             # [0, 63], same truncation as before

    if op == "MOVE":
        command = 0 << 7                        # 0000_0000
        command |= (spd < 0 and speed_bits > 0) << 6   # dir bit only if moving
        command |= speed_bits
    elif op == "TURN":
        turn_dir = kwargs.get("turn_dir")
        if turn_dir not in ("LEFT", "RIGHT"):
            print(f"[ERR] UART.py: Invalid turn_dir {turn_dir!r}, sending STOP.")
            return (0).to_bytes(1, "big")
        command = 1 << 7	                    # 1000_0000
        command |= (turn_dir == "RIGHT") << 6
        command |= speed_bits
    else:
        print(f"[ERR] UART.py: Unknown op {op!r}, sending STOP.")
        return (0).to_bytes(1, "big")

    try:
        return command.to_bytes(1, "big")
    except OverflowError:
        print("[ERR] UART.py: Invalid command generated, sending STOP.")
        return (0).to_bytes(1, "big")


#this is for constant movement if it doesnt work remove it and change other stuff

def _extract_yaw_deg(telemetry):
    """Get BNO085 yaw from the latest telemetry dictionary."""
    if not isinstance(telemetry, dict):
        return None

    imu = telemetry.get("imu", {})
    yaw = imu.get("yaw_deg")

    try:
        return float(yaw)
    except (TypeError, ValueError):
        return None


def _signed_angle_diff_deg(current_deg, start_deg):
    """
    Signed angular difference in range [-180, 180).

    Positive = LEFT / counterclockwise
    Negative = RIGHT / clockwise
    """
    return (
        (current_deg - start_deg + 180.0) % 360.0
    ) - 180.0


def execute_imu_turn(
    serial_conn,
    command,
    args,
    get_current_telemetry,
    fallback_duration_s
):
    """
    Execute a TURN using BNO085 yaw feedback.

    AEGIS convention confirmed by physical testing:

        LEFT  = positive yaw change
        RIGHT = negative yaw change

    Old calibrated turn timing is retained only as a fallback
    when a valid yaw is unavailable BEFORE the turn starts.

    If IMU information disappears during a turn, the rover stops
    instead of blindly continuing on timing.
    """

    global emergency_stop

    turn_dir = str(
        args.get("turn_dir", "LEFT")
    ).upper()

    target_deg = float(
        args.get("turn_degrees", 15)
    )

    direction_sign = (
        1.0 if turn_dir == "LEFT" else -1.0
    )

    # Stop slightly early because telemetry + motor stopping have latency.
    # We will tune this after physical testing.
    STOP_EARLY_DEG = min(10.0, max(2.0, target_deg * 0.20))

    # There is intentionally NO movement-duration timeout here.
    # Normal IMU-controlled turns continue until the requested
    # measured yaw change is reached.

    # This protects against the IMU itself disappearing, not
    # against a slow turn.
    YAW_LOSS_TIMEOUT_S = 2.0

    # Body-to-obstacle distance that stops a spin turn.
    TURN_STOP_CM = 20.0

    # ----------------------------------------------------------
    # GET START YAW
    # ----------------------------------------------------------

    start_yaw = None
    start_wait_deadline = time.time() + 1.5

    while time.time() < start_wait_deadline:

        start_yaw = _extract_yaw_deg(
            get_current_telemetry()
        )

        if start_yaw is not None:
            break

        time.sleep(0.05)

    # ----------------------------------------------------------
    # FALLBACK IF IMU IS NOT AVAILABLE BEFORE MOVEMENT
    # ----------------------------------------------------------

    if start_yaw is None:
        print("[SAFE] IMU unavailable; turn canceled.")
        return {
            "status": "failed",
            "reason": "No valid IMU yaw before turn",
            "imu_controlled": False,
            "fallback_used": False,
            "requested_turn_degrees": target_deg,
            "actual_turn_degrees": None
        }

    print(
        f"[IMU TURN] START | "
        f"direction={turn_dir} | "
        f"target={target_deg:.1f} deg | "
        f"start_yaw={start_yaw:.1f} deg"
    )

    # ----------------------------------------------------------
    # CLOSED-LOOP TURN
    # ----------------------------------------------------------

    start_time = time.time()

    last_valid_yaw_time = start_time
    last_yaw = start_yaw
    last_progress_yaw = start_yaw
    last_progress_time = start_time

    progress_deg = 0.0
    reason = None
    status = "failed"
    blocked_side = None      # AEGIS_TURN_AWAY_V1
    away_start_cm = {}

    stop_threshold = max(
        0.0,
        target_deg - STOP_EARLY_DEG
    )

    try:

        while True:

            now = time.time()
            elapsed = now - start_time

            # AEGIS_FASTER_TURNS_V1: sized from the MEASURED turn rate
            # (Dec 14: 4-6 deg/s at 0.72), not the old 30 deg/s guess that
            # cut LEFT 90 at 58 deg. Assume >= 3 deg/s, plus 4 s.
            if elapsed > max(8.0, target_deg / 3.0 + 4.0):
                reason = "Turn watchdog timeout"
                print("[SAFE] Turn watchdog timeout; STOP.")
                break

            # ------------------------------------------
            # EMERGENCY STOP
            # ------------------------------------------

            if emergency_stop or autopilot_shutdown:

                reason = "Emergency stop active"
                print("[SAFE] Emergency stop during IMU turn.")
                break

            telemetry = get_current_telemetry()

            yaw = _extract_yaw_deg(
                telemetry
            )

            # ------------------------------------------
            # VALID YAW
            # ------------------------------------------

            if yaw is not None:

                stamp = (
                    telemetry.get("_rx_monotonic_s")
                    if isinstance(telemetry, dict)
                    else None
                )

                age = (
                    time.monotonic() - float(stamp)
                    if isinstance(stamp, (int, float))
                    else float("inf")
                )

                if not (0.0 <= age <= 1.6):   # AEGIS_TELEMETRY_1HZ_V1: was 1.2
                    reason = "Stale or missing IMU telemetry"
                    print("[SAFE] Stale IMU telemetry; STOP.")
                    break

                # AEGIS_TURN_CLEARANCE_V1
                # A spin turn sweeps the rover's corners through space the
                # front sensors don't see. Stop if any VALID ultrasonic is
                # very close. Invalid readings don't block a turn (they are
                # unknown, and blocking on them would make every turn fail),
                # but they are reported.
                us = telemetry.get("ultrasonics", {}) or {}
                # AEGIS_TURN_AWAY_V1: the side sensor on the side the rover
                # turns AWAY from (right_cm on a LEFT turn) only stops the
                # turn if that object gets closer, or under 8 cm. Before,
                # an object at 16-19 cm on the right blocked every turn,
                # including the LEFT turn that escapes it (runs 13:41/13:48).
                away_key = "right_cm" if turn_dir == "LEFT" else "left_cm"
                close = []
                for key in ("left_cm", "center_cm", "right_cm", "rear_cm"):
                    try:
                        d = float(us.get(key))
                    except (TypeError, ValueError):
                        continue
                    if not (math.isfinite(d) and 2.0 <= d < TURN_STOP_CM):
                        continue
                    if key == away_key and d >= 8.0:
                        first = away_start_cm.setdefault(key, d)
                        if d > first - 3.0:
                            continue
                    close.append((d, key))
                if close:
                    d, key = min(close)
                    blocked_side = {
                        "left_cm": "LEFT", "right_cm": "RIGHT",
                        "center_cm": "FRONT", "rear_cm": "REAR",
                    }[key]
                    reason = (
                        f"Ultrasonic {key} {d:.0f} cm < "
                        f"{TURN_STOP_CM:.0f} cm during turn"
                    )
                    print(f"[SAFE] {reason}; STOP.")
                    break

                if abs(
                    _signed_angle_diff_deg(yaw, last_progress_yaw)
                ) >= 0.4:
                    last_progress_yaw = yaw
                    last_progress_time = now

                elif now - last_progress_time > 1.3:
                    reason = "IMU yaw stopped changing"
                    print("[SAFE] IMU yaw stalled; STOP.")
                    break

                last_valid_yaw_time = now

                signed_delta = (
                    _signed_angle_diff_deg(
                        yaw,
                        start_yaw
                    )
                )

                progress_deg = (
                    direction_sign
                    * signed_delta
                )

                last_yaw = yaw

                remaining = (
                    target_deg
                    - progress_deg
                )

                print(
                    f"[IMU TURN] "
                    f"yaw={yaw:7.1f} | "
                    f"progress={progress_deg:6.1f}/{target_deg:.1f} deg | "
                    f"remaining={remaining:6.1f}"
                )

                # --------------------------------------
                # TARGET REACHED
                # --------------------------------------

                if progress_deg >= stop_threshold:

                    status = "completed"
                    reason = "IMU target reached"

                    print(
                        "[IMU TURN] Target reached. "
                        "Stopping motors."
                    )

                    break

                # --------------------------------------
                # WRONG DIRECTION PROTECTION
                # --------------------------------------

                if progress_deg < -5.0:

                    reason = (
                        "Yaw changed opposite requested "
                        "turn direction"
                    )

                    print(
                        "[SAFE] IMU indicates rover is "
                        "turning the wrong direction."
                    )

                    break

            # ------------------------------------------
            # IMU LOST
            # ------------------------------------------

            elif (
                now - last_valid_yaw_time
                > YAW_LOSS_TIMEOUT_S
            ):

                reason = "BNO085 yaw lost during turn"

                print(
                    "[SAFE] BNO085 yaw lost during turn."
                )

                break

            # Keep commanding the turn.
            serial_conn.write(command)

            # 10 Hz command/control loop.
            time.sleep(0.1)

    finally:

        # ALWAYS STOP MOTORS
        stop_command = generate_command(
            op="MOVE",
            spd=0.0
        )

        if stop_command is not None:
            serial_conn.write(stop_command)

    # ----------------------------------------------------------
    # MEASURE FINAL SETTLED YAW
    # ----------------------------------------------------------

    time.sleep(0.25)

    end_yaw = _extract_yaw_deg(
        get_current_telemetry()
    )

    # If the immediate settled reading was missed, use the
    # most recent valid yaw that controlled the turn.
    if end_yaw is None:
        end_yaw = last_yaw

    actual_turn_deg = None

    if end_yaw is not None:

        final_delta = _signed_angle_diff_deg(
            end_yaw,
            start_yaw
        )

        actual_turn_deg = (
            direction_sign
            * final_delta
        )

    elapsed = time.time() - start_time

    # If movement occurred but the target was not completed,
    # report it as a partial turn so the map can still record
    # the real heading change.
    if (
        status != "completed"
        and actual_turn_deg is not None
        and actual_turn_deg > 0.5
        and reason !=
            "Yaw changed opposite requested turn direction"
    ):
        status = "partial"

    print(
        f"[IMU TURN] END | "
        f"start={start_yaw:.1f} | "
        f"end={end_yaw if end_yaw is not None else 'N/A'} | "
        f"actual={actual_turn_deg if actual_turn_deg is not None else 'N/A'} | "
        f"status={status}"
    )

    return {
        "status": status,
        "reason": reason,
        "imu_controlled": True,
        "fallback_used": False,
        "requested_turn_degrees": target_deg,
        "actual_turn_degrees": actual_turn_deg,
        "start_yaw_deg": start_yaw,
        "end_yaw_deg": end_yaw,
        "movement_duration_s": elapsed,
        # AEGIS_TURN_AWAY_V1: which ultrasonic stopped the turn, if any.
        "blocked_side": blocked_side,
    }


def execute_supervised_movement(serial_conn, command, args, get_current_telemetry, duration_s=1.5 ):
    """
    Continuously resend an AI movement command for a short period
    while monitoring ultrasonic telemetry.

    Stops early if an obstacle becomes too close or telemetry is lost.
    """

    global emergency_stop

    # Temporary safety distances.
    # We can tune these after checking the ultrasonic sensors.
    FRONT_STOP_CM = 35.0
    REAR_STOP_CM = 35.0

    # AEGIS_MOVE_REASONS_V1
    # Telemetry arrives at 10 Hz. At ~0.4 m/s a 3 s old packet means the
    # rover may have driven ~1.2 m blind, far past the 35 cm stop distance.
    MAX_TELEMETRY_AGE_S = 1.6   # AEGIS_TELEMETRY_1HZ_V1: the older Mega firmware sends every 1.034 s (measured Dec 14); 1.0 s stopped moves at random

    # AEGIS_FORWARD_GATE_V2
    # The Mega reports 0 cm when an HC-SR04 hears no echo, which is
    # normal in open space (nothing within 4 m, or an angled surface).
    # Before, one 0 on front-left or front-right blocked every forward
    # MOVE, so the rover often could not move in exactly the open areas
    # it should drive into. Now: a VALID close reading still stops the
    # rover, but missing echoes only limit how long it may drive with
    # no valid front reading at all.
    NO_FRONT_ECHO_MAX_S = 2.0
    # With the center sensor unreliable, a valid side reading under
    # this distance stops the rover (was 100 cm).
    SIDE_ONLY_STOP_CM = 35.0  # AEGIS_SIDE_ONLY_35_V1: was 60; angled side sensor at 52 cm blocked a 1.47 m LiDAR-clear MOVE
    no_front_echo_since = None

    stop_info = {}

    def stop_because(reason, sensor=None, reading=None, threshold=None, age=None):
        stop_info.update({
            "reason": reason,
            "sensor": sensor,
            "reading_cm": reading,
            "threshold_cm": threshold,
            "telemetry_age_s": None if age is None else round(age, 2),
        })
        print(f"[SAFE] {reason}; STOP.")

    def valid_cm(value):
        try:
            d = float(value)
            return math.isfinite(d) and 2.0 <= d <= 400.0
        except (TypeError, ValueError, OverflowError):
            return False

    # Get movement information once
    op = args.get("op")
    spd = args.get("spd", 0.0)

    # duration_s is calculated by the caller.
    print(f"[AI] Movement duration: {duration_s:.3f}s")

    start_time = time.time()
    issued_movement = False

    try:
        while (time.time() - start_time) < duration_s:

            # Controller emergency stop always wins
            if emergency_stop or autopilot_shutdown:
                stop_because("controller emergency stop or shutdown")
                break

            try:
                telemetry = get_current_telemetry()
            except Exception as exc:
                stop_because(f"telemetry read failed: {exc!r}")
                break

            if not isinstance(telemetry, dict):
                stop_because("telemetry lost")
                break

            stamp = telemetry.get("_rx_monotonic_s")

            if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
                stop_because("telemetry has no receive timestamp")
                break

            age_s = time.monotonic() - stamp

            if age_s < 0 or age_s > MAX_TELEMETRY_AGE_S:
                stop_because("stale telemetry", age=age_s)
                break

            ultrasonics = telemetry.get("ultrasonics", {})

            left = ultrasonics.get("left_cm")
            center = ultrasonics.get("center_cm")
            right = ultrasonics.get("right_cm")
            rear = ultrasonics.get("rear_cm")

            # ------------------------------------------
            # FORWARD SAFETY
            # ------------------------------------------

            if op == "MOVE" and spd > 0:

                # Invalid (0 / out of range) readings are UNKNOWN:
                # they never count as clear, and they never count
                # as an obstacle either.
                named = {
                    k: v for k, v in (
                        ("left_cm", left),
                        ("center_cm", center),
                        ("right_cm", right),
                    )
                    if valid_cm(v)
                }

                if not named:
                    if no_front_echo_since is None:
                        no_front_echo_since = time.time()
                    elif (
                        time.time() - no_front_echo_since
                        > NO_FRONT_ECHO_MAX_S
                    ):
                        stop_because(
                            "no valid front ultrasonic for "
                            f"{NO_FRONT_ECHO_MAX_S:.0f} s (UNKNOWN); "
                            "LiDAR is the only front check",
                            sensor="left_cm/center_cm/right_cm",
                            age=age_s,
                        )
                        break
                else:
                    no_front_echo_since = None

                if "center_cm" not in named:
                    sides = {
                        k: v for k, v in named.items()
                        if k != "center_cm"
                    }
                    if sides and min(sides.values()) < SIDE_ONLY_STOP_CM:
                        worst = min(sides, key=sides.get)
                        stop_because(
                            "center ultrasonic invalid and side "
                            f"clearance under {SIDE_ONLY_STOP_CM:.0f} cm",
                            sensor=worst,
                            reading=sides[worst],
                            threshold=SIDE_ONLY_STOP_CM,
                            age=age_s,
                        )
                        break

                front_readings = list(named.values()) or [float("inf")]

                if min(front_readings) < FRONT_STOP_CM:
                    worst = min(named, key=named.get)
                    stop_because(
                        "front ultrasonic obstacle",
                        sensor=worst,
                        reading=named[worst],
                        threshold=FRONT_STOP_CM,
                        age=age_s,
                    )
                    break

            # ------------------------------------------
            # REVERSE SAFETY
            # ------------------------------------------

            if op == "MOVE" and spd < 0:

                if not valid_cm(rear):
                    stop_because(
                        "rear ultrasonic invalid (UNKNOWN)",
                        sensor="rear_cm", reading=rear, age=age_s,
                    )
                    break

                if rear < REAR_STOP_CM:
                    stop_because(
                        "rear ultrasonic obstacle",
                        sensor="rear_cm", reading=rear,
                        threshold=REAR_STOP_CM, age=age_s,
                    )
                    break

            # Keep sending the same movement command
            serial_conn.write(command)
            issued_movement = True

            # Roughly 10 Hz, similar to manual control behavior
            time.sleep(0.1)

    finally:
        # ALWAYS stop at the end of the segment
        serial_conn.write(
            generate_command(
                op="MOVE",
                spd=0.0
            )
        )

    actual_s = round(
        min(max(time.time() - start_time, 0.0), duration_s), 3
    )
    if not issued_movement:
        status = "blocked"
        actual_s = 0.0
    elif actual_s >= duration_s - 0.12:
        status = "completed"
    else:
        status = "partial"

    print(f"[AI] Movement result: {status}, {actual_s:.2f}s")
    result = {
        "status": status,
        "movement_duration_s": actual_s,
        "requested_duration_s": duration_s
    }
    if stop_info:
        # Tells Luna exactly WHY a MOVE was blocked or cut short, so it
        # can choose a different action instead of retrying the same one.
        result["stopped_by"] = dict(stop_info)
    return result


def give_controls_to_autopilot(serial_conn: Serial, trip_json: str, dump_folder: str, tripping: bool, ugv_cam ) -> None:

    print("[INI] UART.py: LLM Autopilot Enabled.")

    from rover.autopilot import Autopilot
    spartan = Autopilot()

    def get_current_telemetry():
        # AEGIS_TELEMETRY_IN_MEMORY_V1: newest frame from memory; the
        # file is only a fallback (tests, or before the first frame).
        mem = latest_telemetry_in_memory()
        if mem is not None:
            return mem
        return file_utils.get_latest_telemetry(
            filepath=dump_folder,
            filename=trip_json
        )

    while tripping and not autopilot_shutdown:

        telemetry = get_current_telemetry()

        if isinstance(telemetry, dict):
            ultrasonics = telemetry.get(
                "ultrasonics",
                {}
            )

            print(
                "[ULTRASONIC DEBUG] "
                f"left={ultrasonics.get('left_cm')} | "
                f"center={ultrasonics.get('center_cm')} | "
                f"right={ultrasonics.get('right_cm')} | "
                f"rear={ultrasonics.get('rear_cm')} | "
                f"lidar={ultrasonics.get('lidar_cm')}"
            )

        if telemetry is None:
            print("[ERR] UART.py: No telemetry available for autopilot.")

            serial_conn.write(
                generate_command(
                    op="MOVE",
                    spd=0.0
                )   
            )
            time.sleep(0.2)
            continue

        actions = spartan.decide_actions(
            telemetry,
            scanner,
            ugv_cam,
            dump_folder,
            get_current_telemetry
        )

        if autopilot_shutdown:
            serial_conn.write(generate_command(op="MOVE", spd=0.0))
            break

        moved_this_cycle = False   # AEGIS_FASTER_PACE_V1

        for action in actions:

            name = action.function.name
            args = json.loads(
                action.function.arguments or "{}"
            )
            if name == "move_rover":
                moved_this_cycle = True

            if name == "move_rover":

                print("[AI] GPT requested rover movement:")
                print(args)

                if emergency_stop:
                    print("[SAFE] AI movement blocked by emergency stop.")

                    serial_conn.write(
                        generate_command(
                            op="MOVE",
                            spd=0.0
                        )
                    )

                    spartan.add_tool_result(
                        action.id,
                        {
                            "status": "blocked",
                            "reason": "Emergency stop active"
                        }
                    )

                    continue

                op = args.get("op")
                spd = args.get("spd", 0.0)
                turn_dir = args.get("turn_dir")

                try:

                    if op == "MOVE":
                        # AEGIS_MOTION_CALIBRATION_V1
                        # Luna chooses direction and distance; the rover
                        # always drives at the calibrated cruise speed, so
                        # Luna can't pick a speed in the motor dead band.
                        try:
                            requested_spd = float(spd)
                        except (TypeError, ValueError):
                            requested_spd = 1.0
                        direction = -1.0 if requested_spd < 0 else 1.0
                        spd = direction * _motion.CRUISE_SPD

                        distance_m = args.get("distance_m")

                        # AEGIS_MEASURED_MOVE_CAP_V1: a forward MOVE never goes
                        # past the free travel re-measured from the last scan
                        # (replay: Luna asked 1.05 m with 0.0 m measured).
                        measured = None
                        try:
                            ss = spartan._since_last_scan() or {}
                            if "source" in ss:
                                measured = ss.get("estimated_travel_left_m", "unknown")
                        except Exception:
                            measured = None
                        if direction > 0 and measured is not None:
                            if measured == "unknown" or measured is None:
                                cap = 0.5      # nothing measured that way: short probe only
                            else:
                                cap = measured + 0.10
                            if cap < 0.25:
                                print(f"[AI] MOVE refused: measured free travel ahead {measured} m.")
                                spartan.add_tool_result(action.id, {
                                    "command": args,
                                    "status": "blocked",
                                    "reason": (f"No measured free travel straight ahead "
                                               f"({measured} m). Turn toward best_direction "
                                               "with then_move=true instead."),
                                })
                                continue
                            req = float(distance_m) if distance_m is not None else None
                            if req is None or req > cap:
                                print(f"[AI] MOVE capped to measured free travel: {cap:.2f} m "
                                      f"(asked {req}).")
                                distance_m = round(cap, 2)
                                args["distance_m"] = distance_m

                        if distance_m is not None:
                            duration_s = _motion.duration_for_distance(distance_m)
                        else:
                            duration_s = float(args.get("move_duration_s", 1.5))
                        duration_s = max(0.2, min(20.0, duration_s))

                        args["spd"] = spd
                        args["move_duration_s"] = round(duration_s, 2)
                        args["planned_distance_m"] = round(
                            duration_s * _motion.CRUISE_M_PER_S, 2
                        )

                        command = generate_command(
                            op="MOVE",
                            spd=spd
                        )

                        print(
                            f"[AI] MOVE | "
                            f"{'FWD' if direction > 0 else 'REV'} "
                            f"{args['planned_distance_m']:.2f} m | "
                            f"speed={spd:.2f} | "
                            f"time={duration_s:.2f}s"
                        )

                    elif op == "TURN":
                        turn_dir = args.get("turn_dir", "LEFT")
                        turn_degrees = args.get("turn_degrees", 15)

                        # Only allow calibrated 15-degree increments.
                        # AEGIS_BIG_TURNS_V1: IMU closed-loop turns; since_last_scan
                        # uses the measured heading, so small errors self-correct.
                        # AEGIS_TURN_THEN_MOVE_V1: any 15-degree step up to 150
                        # (progress is a wrapped angle, so stay clear of 180).
                        allowed_turns = list(range(15, 151, 15))

                        if turn_degrees not in allowed_turns:
                            turn_degrees = min(
                                allowed_turns,
                                key=lambda x: abs(x - turn_degrees)
                            )

                        if turn_dir == "LEFT":
                            spd = LEFT_TURN_SPEED
                            duration_s = (
                                turn_degrees / 15.0
                            ) * LEFT_SECONDS_PER_15_DEG

                        else:
                            spd = RIGHT_TURN_SPEED
                            duration_s = (
                                turn_degrees / 15.0
                            ) * RIGHT_SECONDS_PER_15_DEG

                        args["spd"] = spd
                        args["turn_degrees"] = turn_degrees

                        command = generate_command(
                            op="TURN",
                            spd=spd,
                            turn_dir=turn_dir
                        )

                        print(
                            f"[AI] TURN {turn_dir}: "
                            f"{turn_degrees} deg | "
                            f"speed={spd:.2f} | "
                            f"time={duration_s:.2f}s"
                        )
                        

                    if command is not None:
                        #this stuff too is for the constant movement if it doesnt work remove it and change other stuff
                        print(
                            f"[AI] Executing supervised movement: {args}"
                        )

                        print(
                            f"[DEBUG] Sending command byte: "
                            f"{int.from_bytes(command, 'big')} "
                            f"binary={int.from_bytes(command, 'big'):08b}"
                        )

                        if op == "TURN":

                            movement_result = execute_imu_turn(
                                serial_conn=serial_conn,
                                command=command,
                                args=args,
                                get_current_telemetry=get_current_telemetry,
                                fallback_duration_s=duration_s
                            )

                        else:

                            movement_result = execute_supervised_movement(
                                serial_conn=serial_conn,
                                command=command,
                                args=args,
                                get_current_telemetry=get_current_telemetry,
                                duration_s=duration_s
                            )


                        tool_result = {
                            "command": args
                        }

                        tool_result.update(
                            movement_result
                        )

                        # AEGIS_TURN_THEN_MOVE_V1: one decision = turn to the
                        # free direction AND drive it, no extra Luna call.
                        turned_ok = (
                            op == "TURN"
                            and movement_result.get("status") == "completed"
                        )
                        if args.get("then_move") and turned_ok and not emergency_stop:
                            spartan.add_tool_result(action.id, tool_result, send_to_memory=False)
                            ss = spartan._since_last_scan() or {}
                            free_m = ss.get("estimated_travel_left_m")
                            if isinstance(free_m, (int, float)) and free_m >= 0.25:
                                dist = min(free_m, _motion.MAX_MOVE_DISTANCE_M)
                                move_s = max(0.2, min(20.0, _motion.duration_for_distance(dist)))
                                move_args = {
                                    "op": "MOVE",
                                    "spd": _motion.CRUISE_SPD,
                                    "distance_m": round(dist, 2),
                                    "move_duration_s": round(move_s, 2),
                                    "planned_distance_m": round(move_s * _motion.CRUISE_M_PER_S, 2),
                                }
                                print(f"[AI] THEN MOVE | FWD {move_args['planned_distance_m']:.2f} m "
                                      f"(re-measured free travel {free_m:.2f} m)")
                                move_result = execute_supervised_movement(
                                    serial_conn=serial_conn,
                                    command=generate_command(op="MOVE", spd=_motion.CRUISE_SPD),
                                    args=move_args,
                                    get_current_telemetry=get_current_telemetry,
                                    duration_s=move_s,
                                )
                                combined = {"command": move_args}
                                combined.update(move_result)
                                combined["after_turn"] = tool_result
                                spartan.add_tool_result(action.id, combined)
                            else:
                                tool_result["then_move_skipped"] = (
                                    f"free travel at the new heading is {free_m} m (< 0.25 m)"
                                )
                                spartan.add_tool_result(action.id, tool_result, record=False)
                        else:
                            if args.get("then_move") and op == "TURN":
                                tool_result["then_move_skipped"] = "the turn did not complete"
                            spartan.add_tool_result(
                                action.id,
                                tool_result
                            )

                        # ------------------------------------------
                        # FRESH CAMERA IMAGE AFTER MOVEMENT
                        # ------------------------------------------

                        if ugv_cam is not None and ugv_cam.connected:

                            print("[AI] Capturing fresh camera image after movement.")

                            # Give motor current / electrical noise a moment to settle
                            time.sleep(0.2)   # AEGIS_FASTER_PACE_V1: was 0.75

                            camera_filename = ugv_cam.capture_image(
                                filepath=dump_folder
                            )

                            if camera_filename is not None:

                                print(
                                    f"[AI] Post-movement camera image saved: "
                                    f"{camera_filename}"
                                )

                                spartan.add_camera_observation(
                                    camera_filename
                                )

                                print(
                                    "[AI] Fresh post-movement camera image "
                                    "added to navigation memory."
                                )

                            else:
                                print(
                                    "[AI] Post-movement camera capture failed."
                                )

                    else:
                        spartan.add_tool_result(
                            action.id,
                            {
                                "status": "failed",
                                "reason": "generate_command returned None"
                            }
                        )

                except Exception as e:

                    print(
                        f"[ERR] AI movement failed: {e}"
                    )

                    spartan.add_tool_result(
                        action.id,
                        {
                            "status": "failed",
                            "reason": str(e)
                        }
                    )

            elif name == "no_op":

                print("[AI] GPT decided not to move.")
                print(args)

                serial_conn.write(
                    generate_command(
                        op="MOVE",
                        spd=0.0
                    )
                )

                spartan.add_tool_result(
                    action.id,
                    {
                        "status": "completed",
                        "result": "Rover remained stationary"
                    }
                )

        # AEGIS_FASTER_PACE_V1: go straight to the next decision after a
        # MOVE/TURN (was a fixed 3 s); keep 3 s after no_op / no action so
        # a waiting rover does not spam the API.
        time.sleep(0.3 if moved_this_cycle else 3)

def run_comms() -> None:
    """
    Establishes bidirectional UART communication between the Arduino and
    Raspberry Pi. Records the beginning of the trip, creates a trip folder,
    and spawns and joins two threads: one for the controls and one for the 
    telemetry retrieval.
    """
    
    tripping = True

    # Create camera inside UART subprocess
    global manual_photo_camera
    ugv_cam = camera.Camera()
    manual_photo_camera = ugv_cam if ugv_cam.connected else None

    if ugv_cam.connected:
        print("[INI] UART.py: Camera connected.")
    else:
        print("[ERR] UART.py: Camera unavailable.")

    trip_start_timestamp: str = file_utils.get_current_timestamp()
    trip_folder: str = file_utils.make_folder(
        file_utils.TRIPS_FOLDER, trip_start_timestamp)
    print(f"[INI] UART.py: Created trip folder at {trip_folder}.")

    trip_json: str = file_utils.make_telemetry_JSON(filepath=trip_folder)
    print(f"[INI] UART.py: Created trip telemetry JSON at {trip_json}.")

    serial_conn: Serial = open_serial_connection()

    controller_thread = Thread(target=control_UGV,
                                args=[
                                    serial_conn,
                                    trip_folder,
                                    tripping
                                ],
        daemon=True
    )

    telemetry_thread = Thread(target=listen_to_UGV, 
                                args=[
                                    serial_conn, 
                                    trip_json, 
                                    trip_folder, 
                                    controller_thread,
                                    ugv_cam
                                ]
    )

    controller_thread.start()   # Background thread, exit signals tel exit

    telemetry_thread.start()

    time.sleep(0.5) #little delay

    #moves this to last to ahv ethe telemetry generated first and then start the LLM thread, so it has telemetry to work with
    if LLM_DRIVE_ENABLED: 
        autopilot_thread = Thread(target=give_controls_to_autopilot,
                                    args=[
                                        serial_conn,
                                        trip_json,
                                        trip_folder,
                                        tripping,
                                        ugv_cam
                                    ],
            daemon=True
        )
        autopilot_thread.start()

    telemetry_thread.join()