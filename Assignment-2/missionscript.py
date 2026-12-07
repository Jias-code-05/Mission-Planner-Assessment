import time
import math
import os
from pymavlink import mavutil

# ==========================================
# CONFIGURABLE MISSION PARAMETERS
# ==========================================
WAYPOINT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "waypoints.txt.py")

NUM_LAPS = 1                 # Positive integer (Change for Run 2)
ACCEPTANCE_RADIUS = 6.0      # In meters (Change for Run 2)
TARGET_ALTITUDE = 35.0       # Mandatory 35m relative to HOME
CONNECTION_STRING = "tcp:127.0.0.1:5762"

MANDATORY_HOME_LAT = 34.068635 #
MANDATORY_HOME_LON = 72.641571 #

# ==========================================
# HELPER FUNCTIONS
# ==========================================
def log_msg(master, text, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
    """Prints to terminal AND sends to Mission Planner Messages tab."""
    print(text)
    if master:
        # MAVLink STATUSTEXT max length is 50 characters
        for i in range(0, len(text), 49):
            chunk = text[i:i+49].encode('utf-8')
            master.mav.statustext_send(severity, chunk)

def get_distance_meters(lat1, lon1, lat2, lon2):
    """Calculates ground distance in meters between two GPS coordinates."""
    R = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2
    return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1 - a))

def get_param(master, param_name):
    """Fetches a parameter value from ArduPilot."""
    master.mav.param_request_read_send(
        master.target_system, master.target_component,
        param_name.encode('utf-8'), -1
    )
    msg = master.recv_match(type='PARAM_VALUE', blocking=True, timeout=3)
    if msg and msg.param_id.strip('\x00') == param_name:
        return msg.param_value
    return None

def load_waypoints(filepath):
    """Reads and validates 4 GPS waypoints from file."""
    if not os.path.exists(filepath):
        return None, f"File {filepath} not found."
    waypoints = []
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            if len(parts) != 2:
                return None, f"Invalid format in line: {line}"
            try:
                lat, lon = float(parts[0].strip()), float(parts[1].strip())
                if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                    return None, f"Out-of-range coordinates: {lat}, {lon}"
                waypoints.append((lat, lon))
            except ValueError:
                return None, f"Non-numeric coordinates: {line}"
    if len(waypoints) != 4:
        return None, f"Expected exactly 4 waypoints, found {len(waypoints)}."
    return waypoints, "OK"

# ==========================================
# PREFLIGHT CHECKS
# ==========================================
def run_preflight_checks(master):
    log_msg(master, "--- STARTING PREFLIGHT CHECKS ---")
    all_passed = True

    # 1. Active Connection
    hb = master.recv_match(type='HEARTBEAT', blocking=True, timeout=3)
    if hb:
        log_msg(master, "[PASS] Active vehicle connection verified.")
    else:
        log_msg(master, "[FAIL] No heartbeat from vehicle.")
        return False

    # 2. Configurable Inputs Validation
    waypoints, wp_msg = load_waypoints(WAYPOINT_FILE)
    if waypoints and isinstance(NUM_LAPS, int) and NUM_LAPS > 0 and ACCEPTANCE_RADIUS > 0:
        log_msg(master, f"[PASS] Inputs valid: 4 WPs, {NUM_LAPS} laps, {ACCEPTANCE_RADIUS}m rad.")
    else:
        log_msg(master, f"[FAIL] Invalid inputs: {wp_msg} / Laps / Radius.")
        all_passed = False

    # 3. Valid GPS & Position
    gps = master.recv_match(type='GPS_RAW_INT', blocking=True, timeout=3)
    if gps and gps.fix_type >= 3:
        log_msg(master, f"[PASS] GPS 3D Fix active (Sats: {gps.satellites_visible}).")
    else:
        log_msg(master, "[FAIL] No valid 3D GPS fix.")
        all_passed = False

    # 4. Verify HOME Location
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_GET_HOME_POSITION, 0, 0, 0, 0, 0, 0, 0, 0
    )
    home = master.recv_match(type='HOME_POSITION', blocking=True, timeout=3)
    if home:
        h_lat = home.latitude / 1e7
        h_lon = home.longitude / 1e7
        dist_err = get_distance_meters(h_lat, h_lon, MANDATORY_HOME_LAT, MANDATORY_HOME_LON)
        if dist_err < 5.0:
            log_msg(master, f"[PASS] HOME verified ({h_lat:.6f}, {h_lon:.6f}).")
        else:
            log_msg(master, f"[FAIL] HOME mismatch! Off by {dist_err:.1f}m.")
            all_passed = False
    else:
        log_msg(master, "[FAIL] Could not retrieve HOME position.")
        all_passed = False

        # 5. Geofence Enabled & Polygon Uploaded Check (ArduCopter 4.8+)
    fence_enable = get_param(master, "FENCE_ENABLE")
    fence_alt_max = get_param(master, "FENCE_ALT_MAX")
    
    # Request fence item count via MAVLink Mission Protocol
    master.mav.mission_request_list_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_MISSION_TYPE_FENCE
    )
    fence_msg = master.recv_match(type='MISSION_COUNT', blocking=True, timeout=3)
    fence_count = fence_msg.count if fence_msg else 0

    if fence_enable == 1 and fence_count >= 4:
        if fence_alt_max is None or fence_alt_max > TARGET_ALTITUDE:
            log_msg(master, f"[PASS] Geofence enabled ({fence_count} pts, MaxAlt: {fence_alt_max}m).")
        else:
            log_msg(master, f"[FAIL] FENCE_ALT_MAX ({fence_alt_max}m) <= 35m mission.")
            all_passed = False
    else:
        log_msg(master, f"[FAIL] Geofence disabled or missing points (found {fence_count}).")
        all_passed = False


        # 6. Pre-arm System Health Check
    ekf = master.recv_match(type='EKF_STATUS_REPORT', blocking=True, timeout=3)
    sys_status = master.recv_match(type='SYS_STATUS', blocking=True, timeout=3)
    if sys_status and ekf:
        # Check EKF velocity & horizontal position flags (flags 1 and 8)
        ekf_ok = bool(ekf.flags & 1) and bool(ekf.flags & 8)
        if ekf_ok:
            log_msg(master, "[PASS] Vehicle EKF & pre-arm health checks clear.")
        else:
            log_msg(master, f"[FAIL] EKF/Pre-arm health not ready (flags: {ekf.flags}).")
            all_passed = False
    else:
        log_msg(master, "[FAIL] Could not read vehicle health telemetry.")
        all_passed = False
    return all_passed, waypoints


# ==========================================
# MAIN MISSION EXECUTION
# ==========================================
def main():
    print(f"Connecting to SITL on {CONNECTION_STRING}...")
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    master.wait_heartbeat()

    # Request data streams so telemetry arrives smoothly
    master.mav.request_data_stream_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
    )
    time.sleep(1)

    passed, waypoints = run_preflight_checks(master)
    if not passed:
        log_msg(master, "ABORTING: Preflight checks failed. Will NOT arm.")
        return

    log_msg(master, "ALL CHECKS PASSED! Starting autonomous mission...")

    # Switch to GUIDED mode
    mode_id = master.mode_mapping()['GUIDED']
    master.mav.set_mode_send(
        master.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id
    )
    time.sleep(1)

    # Arm vehicle
    log_msg(master, "Arming motors...")
    master.arducopter_arm()
    master.motors_armed_wait()
    log_msg(master, "Vehicle ARMED.")

    # Takeoff to 35m
    log_msg(master, f"Taking off to {TARGET_ALTITUDE}m...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, TARGET_ALTITUDE
    )

    while True:
        pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        alt = pos.relative_alt / 1000.0
        if alt >= TARGET_ALTITUDE * 0.95:
            log_msg(master, f"Reached target altitude: {alt:.1f}m")
            break
        time.sleep(0.5)

    # Navigate Laps
    wp_names = ['A', 'B', 'C', 'D']
    for lap in range(1, NUM_LAPS + 1):
        log_msg(master, f"--- Starting Lap {lap} of {NUM_LAPS} ---")
        for idx, (lat, lon) in enumerate(waypoints):
            name = wp_names[idx]
            log_msg(master, f"Lap {lap}: Flying to Waypoint {name}...")
            
            # Send position target in GUIDED mode
            master.mav.set_position_target_global_int_send(
                0, master.target_system, master.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                0b0000111111111000, # Position only
                int(lat * 1e7), int(lon * 1e7), TARGET_ALTITUDE,
                0, 0, 0, 0, 0, 0, 0, 0
            )

            # Wait until within ACCEPTANCE_RADIUS
            while True:
                pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
                curr_lat = pos.lat / 1e7
                curr_lon = pos.lon / 1e7
                dist = get_distance_meters(curr_lat, curr_lon, lat, lon)
                if dist <= ACCEPTANCE_RADIUS:
                    log_msg(master, f"Reached WP {name} (dist: {dist:.1f}m <= {ACCEPTANCE_RADIUS}m).")
                    break
                time.sleep(0.3)

    # Initiate RTL
    log_msg(master, "All laps complete! Initiating RTL...")
    rtl_id = master.mode_mapping()['RTL']
    master.mav.set_mode_send(
        master.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, rtl_id
    )

    # Monitor landing and disarming
    while True:
        hb = master.recv_match(type='HEARTBEAT', blocking=True)
        pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        alt = pos.relative_alt / 1000.0
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if not armed and alt < 1.0:
            log_msg(master, "Landed and DISARMED at HOME. Mission Complete!")
            break
        time.sleep(0.5)

if __name__ == "__main__":
    main()
