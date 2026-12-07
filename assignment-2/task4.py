from pymavlink import mavutil
import time
import csv
import math

TAKEOFF_ALT = 35
WAYPOINT_RADIUS = 6
NO_OF_WAYPOINTS = 4
WAYPOINT_FILE = "waypoints.csv"
LAP_COUNT = 2

EXPECTED_HOME_LAT = 34.068635
EXPECTED_HOME_LON = 72.641571
HOME_TOLERANCE_DEG = 0.0001

master = mavutil.mavlink_connection(
    'tcp:127.0.0.1:5762',
    source_system=1,          # look like part of the vehicle
    source_component=191)     # MAV_COMP_ID_ONBOARD_COMPUTER


def log_status(msg, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
    """Print to terminal and send STATUSTEXT to Mission Planner."""
    print(msg)
    try:
        master.mav.statustext_send(severity, msg.encode("utf-8")[:50])
    except Exception:
        pass


def get_parameter(name, timeout=10):
    """Request an ArduPilot parameter and return its numeric value."""
    master.mav.param_request_read_send(
        master.target_system, master.target_component, name.encode("ascii"), -1
    )

    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(
            type="PARAM_VALUE", blocking=True,
            timeout=min(1, max(0.1, deadline - time.time()))
        )
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue

        param_id = msg.param_id
        if isinstance(param_id, bytes):
            param_id = param_id.decode("ascii", errors="ignore")
        if param_id.rstrip("\x00") == name:
            return float(msg.param_value)
    return None


def load_waypoints(path):
    waypoints = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            lat = float(row["lat"])
            lon = float(row["lon"])
            waypoints.append((lat, lon))
    return waypoints


def validate_waypoints(waypoints):
    if len(waypoints) != NO_OF_WAYPOINTS:
        raise ValueError(
            f"expected {NO_OF_WAYPOINTS} waypoints, found {len(waypoints)}"
        )
    for i, (lat, lon) in enumerate(waypoints, start=1):
        if not -90 < lat < 90:
            raise ValueError(f"waypoint {i}: latitude {lat} out of range")
        if not -180 < lon < 180:
            raise ValueError(f"waypoint {i}: longitude {lon} out of range")


def check_inputs(path=WAYPOINT_FILE):
    try:
        waypoints = load_waypoints(path)
        validate_waypoints(waypoints)
    except FileNotFoundError:
        log_status(f"FAIL: waypoint file not found ({path})")
        return None
    except (KeyError, ValueError) as e:
        log_status(f"FAIL: bad waypoint file ({e})")
        return None
    return waypoints


# 1. Active connection
def check_connection():
    log_status("\nChecking vehicle connection...")
    heartbeat = master.wait_heartbeat(timeout=10)
    if heartbeat is None:
        log_status("FAIL: No heartbeat received from vehicle.")
        return False

    master.mav.request_data_stream_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

    log_status("PASS: Connected to simulated vehicle.")
    return True


# 2. Mission inputs
def check_mission_inputs(waypoints):
    log_status("\nChecking mission inputs...")
    if waypoints is None or len(waypoints) != NO_OF_WAYPOINTS:
        log_status("FAIL: Invalid or incomplete waypoint file.")
        return False

    if not isinstance(LAP_COUNT, int) or LAP_COUNT <= 0:
        log_status("FAIL: Lap count must be a positive integer.")
        return False

    if not math.isfinite(WAYPOINT_RADIUS) or WAYPOINT_RADIUS <= 0:
        log_status("FAIL: Invalid waypoint acceptance radius.")
        return False

    log_status(f"PASS: Inputs valid ({NO_OF_WAYPOINTS} WPs, {LAP_COUNT} laps, {WAYPOINT_RADIUS}m radius).")
    return True


# 3. GPS, position & HOME
def check_gps_and_home():
    log_status("\nChecking GPS and HOME position...")
    gps = None
    position = None
    home = None
    deadline = time.time() + 30

    while time.time() < deadline:
        msg = master.recv_match(
            type=['GPS_RAW_INT', 'GLOBAL_POSITION_INT', 'HOME_POSITION'],
            blocking=True,
            timeout=2
        )
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue

        if msg.get_type() == 'GPS_RAW_INT':
            gps = msg
        elif msg.get_type() == 'GLOBAL_POSITION_INT':
            position = msg
        elif msg.get_type() == 'HOME_POSITION':
            home = msg

        if gps and position and home:
            break

    if gps is None or gps.fix_type < 3:
        log_status(f"FAIL: GPS fix insufficient (fix_type={getattr(gps, 'fix_type', None)}).")
        return False

    if position is None:
        log_status("FAIL: Current position unavailable.")
        return False

    if home is None:
        log_status("FAIL: HOME position not established.")
        return False

    home_lat = home.latitude / 1e7
    home_lon = home.longitude / 1e7
    if (abs(home_lat - EXPECTED_HOME_LAT) > HOME_TOLERANCE_DEG or
            abs(home_lon - EXPECTED_HOME_LON) > HOME_TOLERANCE_DEG):
        log_status(f"FAIL: HOME ({home_lat:.6f}, {home_lon:.6f}) does not match GIKI Ground.")
        return False

    log_status(f"PASS: GPS valid and HOME verified at {home_lat:.6f}, {home_lon:.6f}.")
    return True


# 4. Geofence enabled & altitude compatible
def check_geofence():
    log_status("\nChecking geofence...")
    fence_enable = get_parameter("FENCE_ENABLE")
    if fence_enable is None or int(fence_enable) != 1:
        log_status("FAIL: Geofence is disabled (FENCE_ENABLE must equal 1).")
        return False

    fence_type = get_parameter("FENCE_TYPE")
    if fence_type is None or not (int(fence_type) & 4):
        log_status("FAIL: Polygon geofence is not enabled in FENCE_TYPE.")
        return False

    # Only check altitude limits if the Max Altitude fence bit (bit 0) is enabled
    if int(fence_type) & 1:
        fence_alt_max = get_parameter("FENCE_ALT_MAX")
        rtl_alt_cm = get_parameter("RTL_ALT")
        if fence_alt_max is not None and rtl_alt_cm is not None:
            required_alt = max(TAKEOFF_ALT, max(0.0, rtl_alt_cm / 100.0))
            if fence_alt_max <= 0 or fence_alt_max < required_alt:
                log_status(f"FAIL: FENCE_ALT_MAX ({fence_alt_max:.1f}m) < required ({required_alt:.1f}m).")
                return False

    log_status("PASS: Geofence enabled and compatible with mission.")
    return True


# 5. ArduPilot pre-arm checks
def check_prearm_status():
    log_status("\nChecking ArduPilot pre-arm status...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        401,  # MAV_CMD_RUN_PREARM_CHECKS
        0,
        0, 0, 0, 0, 0, 0, 0
    )

    deadline = time.time() + 5
    ack_received = False
    failures = []

    while time.time() < deadline:
        msg = master.recv_match(
            type=['COMMAND_ACK', 'STATUSTEXT'],
            blocking=True,
            timeout=1
        )
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue

        if msg.get_type() == 'COMMAND_ACK' and msg.command == 401:
            if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                log_status("FAIL: Pre-arm check request was rejected.")
                return False
            ack_received = True

        elif msg.get_type() == 'STATUSTEXT':
            message = msg.text.strip()
            print(f"ArduPilot: {message}")
            if "PreArm:" in message or "Arm:" in message:
                failures.append(message)

    if not ack_received:
        log_status("FAIL: No acknowledgement for pre-arm check request.")
        return False

    if failures:
        log_status("FAIL: ArduPilot reported pre-arm failures.")
        return False

    log_status("PASS: No pre-arm failures reported.")
    return True


def preflight_checks(waypoints):
    log_status("\n========== PREFLIGHT CHECKS ==========")
    checks_passed = (
        check_connection()
        and check_mission_inputs(waypoints)
        and check_gps_and_home()
        and check_geofence()
        and check_prearm_status()
    )

    log_status("\n========== PREFLIGHT RESULT ==========")
    if checks_passed:
        log_status("PASS: All pre-flight checks completed successfully.")
        return True

    log_status("FAIL: Pre-flight checks unsuccessful. Arming prohibited.")
    return False


def set_mode(mode_name):
    mode_id = master.mode_mapping()[mode_name]
    if mode_id is None:
        log_status(f"Mode '{mode_name}' not recognized.")
        return

    log_status(f"Changing mode to: {mode_name}")
    master.set_mode(mode_id)

    while True:
        msg = master.recv_match(type='HEARTBEAT', blocking=True)
        if msg.custom_mode == mode_id:
            log_status(f"Mode {mode_name} changed successfully")
            break


def wait_for_ekf(timeout=60):
    log_status("Waiting for EKF position estimate...")
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type='EKF_STATUS_REPORT', blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.flags & mavutil.mavlink.EKF_POS_HORIZ_ABS:
            log_status("EKF position estimate OK.")
            return
    raise RuntimeError("Timed out waiting for EKF position estimate.")


def arm_drone(retries=5):
    wait_for_ekf()

    for attempt in range(1, retries + 1):
        log_status(f"Arming drone (attempt {attempt}/{retries}).")
        master.arducopter_arm()

        deadline = time.time() + 10
        while time.time() < deadline:
            msg = master.recv_match(
                type=['HEARTBEAT', 'STATUSTEXT'],
                blocking=True,
                timeout=1
            )
            if msg is None:
                continue

            if msg.get_type() == 'STATUSTEXT':
                print(f"ArduPilot message: {msg.text}")

            elif msg.get_type() == 'HEARTBEAT':
                if (msg.get_srcSystem() == master.target_system
                        and msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                    log_status("Drone armed successfully!")
                    return

        time.sleep(2)

    raise RuntimeError("Failed to arm after retries.")


def takeoff(altitude):
    log_status(f"Taking off to {altitude} meters.")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0,
        altitude
    )

    while True:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        if msg.relative_alt / 1000 >= (altitude - 1):
            log_status("Reached target altitude.")
            break


def set_position_target_global_int(lat, lon, alt):
    try:
        master.mav.set_position_target_global_int_send(
            0,
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000,
            int(lat * 1e7),
            int(lon * 1e7),
            float(alt),
            0, 0, 0,
            0, 0, 0,
            0, 0
        )
        return True
    except Exception as e:
        log_status(f"Error sending position target: {e}")
        return False


def get_current_position():
    position = None
    try:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if msg is not None:
            position = (msg.lat / 1e7, msg.lon / 1e7)
    except Exception as e:
        log_status(f"Error getting current position: {e}")
    return position


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = (math.sin(dphi / 2) ** 2
         + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return R * c


def fly_lap(waypoints, wp_radius, lap_num, timeout=120):
    total_waypoints = len(waypoints)
    for i, (target_lat, target_lon) in enumerate(waypoints, start=1):
        log_status(f"Lap {lap_num}/{LAP_COUNT} -> WP {i}/{total_waypoints} ({TAKEOFF_ALT}m)")
        deadline = time.time() + timeout
        last_sent = 0
        while True:
            if time.time() > deadline:
                log_status(f"Timed out on lap {lap_num}, waypoint {i}/{total_waypoints}")
                return False
            if time.time() - last_sent >= 0.5:
                set_position_target_global_int(target_lat, target_lon, TAKEOFF_ALT)
                last_sent = time.time()
            pos = get_current_position()
            if pos is None:
                continue
            if haversine_distance(pos[0], pos[1], target_lat, target_lon) < wp_radius:
                log_status(f"Reached WP {i}/{total_waypoints} on lap {lap_num}")
                break
    return True


def return_to_launch_and_land(timeout=240):
    log_status("Returning to launch using RTL...")
    set_mode("RTL")

    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue

        if not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log_status("Drone landed and disarmed.")
            return True

    raise RuntimeError("Timed out waiting for RTL landing and disarming.")


try:
    waypoints = check_inputs()

    if not preflight_checks(waypoints):
        raise SystemExit("Mission aborted: pre-flight checks failed.")

    log_status("\nStarting mission...")
    set_mode("GUIDED")
    arm_drone()
    takeoff(TAKEOFF_ALT)

    for lap in range(1, LAP_COUNT + 1):
        if not fly_lap(waypoints, WAYPOINT_RADIUS, lap):
            raise RuntimeError(f"Waypoint navigation failed on lap {lap}; aborting mission.")

    return_to_launch_and_land()

finally:
    master.close()