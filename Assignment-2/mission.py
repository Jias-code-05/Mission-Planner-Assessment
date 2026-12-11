import argparse
import csv
import math
import sys
import time

from pymavlink import mavutil

# -------------- SETTINGS -------------                                                                            edit
CONNECTION = "tcp:127.0.0.1:5762"
WAYPOINT_FILE = "waypoints.csv"
HOME_LAT, HOME_LON = 34.068635, 72.641571
ALTITUDE = 35   # m rel to HOME


# ---------- HELPER FUNCTIONS ----------
def say(text):
    print(text)
    if "master" in globals():
        master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, text[:49].encode())


def distance_m(lat1, lon1, lat2, lon2):
    dy = (lat2 - lat1) * 111320
    dx = (lon2 - lon1) * 111320 * math.cos(math.radians(lat1))
    return math.hypot(dx, dy)


def latest(msg_type, timeout=5):
    return master.recv_match(type=msg_type, blocking=True, timeout=timeout)


def get_param(name):
    master.mav.param_request_read_send(master.target_system, master.target_component, name.encode(), -1)
    msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    return msg.param_value if msg else None


def goto(lat, lon, alt):
    master.mav.set_position_target_global_int_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b110111111000,
        int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0)


def wait_until_reached(lat, lon, radius):
    while True:
        goto(lat, lon, ALTITUDE)
        msg = latest("GLOBAL_POSITION_INT")
        d = distance_m(msg.lat / 1e7, msg.lon / 1e7, lat, lon)
        print(f"   {d:.0f} m to go, altitude {msg.relative_alt / 1000:.1f} m")
        if d <= radius:
            return


def load_waypoints(path):
    waypoints = []
    with open(path) as f:
        for row in csv.DictReader(f):
            waypoints.append((row["name"], float(row["lat"]), float(row["lon"])))
    return waypoints


# -------------- READ & VALIDATE INPUTS ------------
parser = argparse.ArgumentParser()
parser.add_argument("--laps")                                                                          #, default="2")              
parser.add_argument("--radius")                                                                          #, default="3")
args = parser.parse_args()

problems = []
if not args.laps.isdigit() or int(args.laps) < 1:
    problems.append("laps must be a positive whole number")
try:
    radius = float(args.radius)
    if radius <= 0:
        problems.append("radius must be greater than 0")
except ValueError:
    problems.append("radius must be a number")
    radius = 0
try:
    waypoints = load_waypoints(WAYPOINT_FILE)
    if len(waypoints) != 4:
        problems.append("waypoint file must have exactly 4 waypoints")
except Exception as error:
    problems.append(f"waypoint file problem: {error}") 
    waypoints = []

if problems:
    for p in problems:
        print("[FAIL]", p)
    print("PREFLIGHT FAILED - NOT ARMING")
    sys.exit(1)
laps = int(args.laps)
print(f"[PASS] inputs OK: {laps} laps, radius {radius} m, 4 waypoints")

# --------------- CONNECT & PRE-FLIGHT CHECKS ------------
master = mavutil.mavlink_connection(CONNECTION)
master.wait_heartbeat(timeout=15)
master.mav.request_data_stream_send(master.target_system, master.target_component,
                                    mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)
say("[PASS] connected to vehicle")

checks_ok = True

gps = latest("GPS_RAW_INT", 30)
if gps and gps.fix_type >= 3 and gps.satellites_visible >= 6:
    say(f"[PASS] GPS fix, {gps.satellites_visible} sats")
else:
    say("[FAIL] no good GPS fix")
    checks_ok = False

master.mav.command_long_send(master.target_system, master.target_component,
                             mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 242, 0, 0, 0, 0, 0, 0)
home = latest("HOME_POSITION", 10)
if home and distance_m(HOME_LAT, HOME_LON, home.latitude / 1e7, home.longitude / 1e7) < 5:
    say("[PASS] HOME matches required location")
else:
    say("[FAIL] HOME missing or wrong")
    checks_ok = False

if get_param("FENCE_ENABLE") == 1:
    say("[PASS] geofence enabled")
else:
    say("[FAIL] geofence not enabled")
    checks_ok = False

fence_alt = get_param("FENCE_ALT_MAX")
if fence_alt and fence_alt > ALTITUDE + 5:
    say(f"[PASS] fence max altitude {fence_alt:.0f} m")
else:
    say("[FAIL] FENCE_ALT_MAX too low for 35 m")
    checks_ok = False

status = None
for _ in range(60):
    status = latest("SYS_STATUS", 2)
    if status and status.onboard_control_sensors_health & 0x10000000:
        break
if status and status.onboard_control_sensors_health & 0x10000000:
    say("[PASS] no pre-arm failures")
else:
    say("[FAIL] ArduPilot pre-arm checks failing")
    checks_ok = False

if not checks_ok:
    say("PREFLIGHT FAILED - NOT ARMING")
    sys.exit(2)
say("PREFLIGHT PASSED")

# ---------------- ARMING AND TAKE OFF ------------------
master.set_mode(4)
master.arducopter_arm()
master.motors_armed_wait()
say("Armed")
master.mav.command_long_send(master.target_system, master.target_component,
                             mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, ALTITUDE)
while True:
    msg = latest("GLOBAL_POSITION_INT")
    if msg.relative_alt / 1000 >= ALTITUDE - 1:
        break
say("Takeoff complete")

# ---------------- LAPS -----------------
for lap in range(1, laps + 1):
    say(f"Lap {lap}/{laps} start")
    for name, lat, lon in waypoints:
        say(f"Going to {name}")
        wait_until_reached(lat, lon, radius)
        say(f"Reached {name}")
    say(f"Lap {lap}/{laps} done")     

# -------------- RTL, LAND, DISARM ------------
say("Starting RTL")
master.set_mode(6)
master.motors_disarmed_wait() 
say("Landed and disarmed. MISSION COMPLETE") 