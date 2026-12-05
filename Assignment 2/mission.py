from pymavlink import mavutil
import math
import sys
import time

# ---------------- Settings (change these between runs) ----------------
WAYPOINT_FILE = "waypoints.csv"
LAPS = 2            # positive integer
RADIUS = 5.0       # waypoint acceptance radius in metres

HOME_LAT = 34.068635
HOME_LON = 72.641571

# ---------------- Connect ----------------
master = mavutil.mavlink_connection("tcp:127.0.0.1:5762")
master.wait_heartbeat()
master.target_system = 1        # the SITL autopilot
master.target_component = 1

# ask the autopilot to send us all telemetry 4 times a second
master.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)


def report(text):
    """Print in the terminal AND show in Mission Planner's Messages tab."""
    print(text)
    master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, text.encode()[:50])


def distance(lat1, lon1, lat2, lon2):
    """Distance in metres between two GPS points (haversine)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * 6371000 * math.asin(math.sqrt(a))


def inside(lat, lon, poly):
    """True if the point is inside the polygon (ray casting)."""
    result = False
    j = len(poly) - 1
    for i in range(len(poly)):
        yi, xi = poly[i]
        yj, xj = poly[j]
        if (yi > lat) != (yj > lat) and lon < (xj - xi) * (lat - yi) / (yj - yi) + xi:
            result = not result
        j = i
    return result


def get_param(name):
    master.mav.param_request_read_send(1, 1, name.encode(), -1)
    msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    return msg.param_value if msg else None


def get_fence():
    """Download the fence polygon drawn in Mission Planner -> list of (lat, lon)."""
    fence_type = mavutil.mavlink.MAV_MISSION_TYPE_FENCE
    master.mav.mission_request_list_send(1, 1, fence_type)
    msg = master.recv_match(type="MISSION_COUNT", blocking=True, timeout=5)
    if msg is None:
        return []
    points = []
    for i in range(msg.count):
        master.mav.mission_request_int_send(1, 1, i, fence_type)
        item = master.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=5)
        if item and item.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
            points.append((item.x / 1e7, item.y / 1e7))
    master.mav.mission_ack_send(1, 1, 0, fence_type)
    return points


# ---------------- Preflight checks ----------------
ok = True

# 1. Connection
report("CHECK connection: PASS")

# 2. GPS / position
gps = master.recv_match(type="GPS_RAW_INT", blocking=True, timeout=5)

# Need to get 3d altitude fix (fix_type >= 3) to be able to take off
if gps and gps.fix_type >= 3:
    report("CHECK GPS: PASS")
else:
    report("CHECK GPS: FAIL (no 3D fix)")
    ok = False

# 3. HOME set and at the assigned location
master.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                             242, 0, 0, 0, 0, 0, 0)       # 242 = HOME_POSITION
home = master.recv_match(type="HOME_POSITION", blocking=True, timeout=5)

# Only valid if within 5 m of the assigned HOME location (to avoid accidentally flying away)
if home and distance(home.latitude / 1e7, home.longitude / 1e7, HOME_LAT, HOME_LON) < 5:
    report("CHECK HOME: PASS")
else:
    report("CHECK HOME: FAIL")
    ok = False

# 4. Waypoint file: exactly 4 lines of "lat,lon"
waypoints = []
try:
    with open(WAYPOINT_FILE) as f:
        for line in f:
            if line.strip():
                lat, lon = line.split(",")
                waypoints.append((float(lat), float(lon)))
    if len(waypoints) != 4:
        raise ValueError("need exactly 4 waypoints")
    report("CHECK waypoint file: PASS")
except Exception as e:
    report(f"CHECK waypoint file: FAIL ({e})")
    ok = False

# 5. Laps and radius
if isinstance(LAPS, int) and LAPS > 0:
    report("CHECK laps: PASS")
else:
    report("CHECK laps: FAIL")
    ok = False

if RADIUS > 0:
    report("CHECK radius: PASS")
else:
    report("CHECK radius: FAIL")
    ok = False

# 6. Geofence enabled and encloses HOME + all waypoints
fence = get_fence()
if get_param("FENCE_ENABLE") != 1:
    report("CHECK fence: FAIL (not enabled)")
    ok = False
#Atleast 3 points are needed to form a fence polygon
elif len(fence) < 3:
    report("CHECK fence: FAIL (no fence uploaded)")
    ok = False
elif not all(inside(lat, lon, fence) for lat, lon in [(HOME_LAT, HOME_LON)] + waypoints):
    report("CHECK fence: FAIL (point outside fence)")
    ok = False
else:
    report("CHECK fence: PASS")

# 7. Autopilot's own pre-arm checks
status = master.recv_match(type="SYS_STATUS", blocking=True, timeout=5)
if status and status.onboard_control_sensors_health & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK:
    report("CHECK pre-arm: PASS")
else:
    report("CHECK pre-arm: FAIL")
    ok = False

# ---------------- Result ----------------
if not ok:
    report("PREFLIGHT FAILED - NOT ARMING")
    sys.exit()

report("PREFLIGHT PASSED")


# ---------------- Mission helpers ----------------
GUIDED = 4      # ArduCopter flight mode numbers
RTL = 6
ALTITUDE = 35   # metres above HOME


def set_mode(mode):
    master.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                                 mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                 mode, 0, 0, 0, 0, 0)


def is_armed():
    """Read the autopilot's heartbeat (skip Mission Planner's) and return armed state."""
    while True:
        hb = master.recv_match(type="HEARTBEAT", blocking=True)
        if hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def position():
    """Current (lat, lon, altitude above HOME)."""
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
    return msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000


def go_to(lat, lon):
    master.mav.set_position_target_global_int_send(
        0, 1, 1, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b110111111000,                 # use position only
        int(lat * 1e7), int(lon * 1e7), ALTITUDE,
        0, 0, 0, 0, 0, 0, 0, 0)


# ---------------- 1. GUIDED mode and arm ----------------
set_mode(GUIDED)
time.sleep(1)
master.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                             1, 0, 0, 0, 0, 0, 0)
while not is_armed():
    pass
report("Armed")

# ---------------- 2. Take off to 35 m ----------------
master.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                             0, 0, 0, 0, 0, 0, ALTITUDE)
report(f"Taking off to {ALTITUDE} m")

# Wait until we reach 95% of the target altitude (to avoid overshoot)
while position()[2] < ALTITUDE * 0.95:
    pass
report("Reached takeoff altitude")

# ---------------- 3. Fly the laps A -> B -> C -> D ----------------
names = ["A", "B", "C", "D"]
for lap in range(1, LAPS + 1):
    report(f"Lap {lap} of {LAPS} started")
    for name, (lat, lon) in zip(names, waypoints):
        go_to(lat, lon)
        # waypoint counts as reached once we are within RADIUS metres
        while True:
            cur_lat, cur_lon, alt = position()
            if distance(cur_lat, cur_lon, lat, lon) <= RADIUS:
                break
        report(f"Lap {lap}: reached WP {name}")
    report(f"Lap {lap} complete")

# ---------------- 4. RTL, land, disarm ----------------
report("All laps done - RTL")
set_mode(RTL)
while is_armed():
    pass
lat, lon, alt = position()
report(f"Landed and disarmed {distance(lat, lon, HOME_LAT, HOME_LON):.1f} m from HOME")