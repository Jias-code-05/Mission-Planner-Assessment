#!/usr/bin/env python3
"""
Automation Assignment 02 - Autonomous Quadcopter Mission (ArduCopter SITL)

Mission:
    preflight checks -> arm -> take off to 35 m (relative to HOME)
    -> fly A, B, C, D for N laps (GUIDED mode, acceptance radius R)
    -> RTL -> verify landing + disarm at HOME

Every mission message is printed in the terminal AND sent as a MAVLink
STATUSTEXT so it also appears in Mission Planner's Messages tab.

Usage (Mission Planner SITL already running):
    python mission.py
    python mission.py --laps 3 --radius 4
    python mission.py --connect tcp:127.0.0.1:5762 --waypoints waypoints.csv

Requires:  pip install pymavlink
"""

import argparse
import csv
import math
import os
import re
import sys
import time
from pathlib import Path

# The fence protocol requires MAVLink 2 for mission_type on requests and replies.
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

mavutil.set_dialect("ardupilotmega")

# ======================================================================
# CONFIGURATION  (edit here, or override with command-line arguments)
# ======================================================================
CONNECTION      = "tcp:127.0.0.1:5762"   # Mission Planner SITL spare port
SCRIPT_DIR      = Path(__file__).resolve().parent
WAYPOINT_FILE   = SCRIPT_DIR / "waypoints.csv"
NUM_LAPS        = 2                      # positive integer
ACCEPT_RADIUS_M = 3.0                    # waypoint acceptance radius (m)

# Compulsory HOME (GIK Institute, Topi) - must not be modified
HOME_LAT = 34.068635
HOME_LON = 72.641571

TAKEOFF_ALT_M = 35.0          # all mission altitudes relative to HOME

# Safety limits
HOME_TOLERANCE_M     = 5.0    # SITL home must be this close to HOME_LAT/LON
MAX_WP_DIST_M        = 400.0  # reject waypoints farther than this from HOME
MIN_WP_SEPARATION_M  = 5.0    # waypoints must be distinct
RADIUS_MIN_M         = 0.5
RADIUS_MAX_M         = 20.0
MAX_LAPS             = 20
FENCE_CLEARANCE_M    = 10.0   # minimum gap between flight path and fence
FENCE_ALT_MARGIN_M   = 10.0   # FENCE_ALT_MAX must exceed mission alt by this
MIN_BATTERY_PCT      = 50     # required to arm
RTL_BATTERY_PCT      = 25     # trigger RTL in flight below this
ALT_TOLERANCE_M      = 2.0    # altitude window for waypoint completion
MIN_GPS_SATS         = 6
LAND_TOLERANCE_M     = 5.0    # landing must be within this of HOME
HEARTBEAT_TIMEOUT_S  = 5.0
PREARM_WAIT_S        = 90     # time allowed for EKF/GPS/pre-arm to settle

# Script identity on the MAVLink network (same system as the vehicle,
# onboard-computer component) so Mission Planner shows its STATUSTEXT
SRC_COMPONENT = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER   # 191
FENCE_MISSION = mavutil.mavlink.MAV_MISSION_TYPE_FENCE
TELEMETRY_TIMEOUT_S = 5.0

# ArduCopter flight modes
MODES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
GUIDED, RTL = 4, 6

EARTH_R = 6378137.0


def local_endpoint(value):
    """Permit only explicit local simulator TCP or UDP listeners."""
    match = re.fullmatch(r"(tcp|udp|udpin):127\.0\.0\.1:([0-9]{1,5})", value)
    if not match or not 1 <= int(match[2]) <= 65535:
        raise ValueError("use tcp:127.0.0.1:PORT or udpin:127.0.0.1:PORT for local SITL")
    return value


# ======================================================================
# Geometry helpers
# ======================================================================
def dist_m(lat1, lon1, lat2, lon2):
    """Great-circle (haversine) distance in metres."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(min(1.0, a)))


def to_xy(lat, lon):
    """Local east/north metres relative to HOME."""
    x = math.radians(lon - HOME_LON) * EARTH_R * math.cos(math.radians(HOME_LAT))
    y = math.radians(lat - HOME_LAT) * EARTH_R
    return x, y


def point_in_polygon(pt, poly):
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xc:
                inside = not inside
    return inside


def dist_to_segment(p, a, b):
    px, py = p
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_polygon_edge(pt, poly):
    return min(dist_to_segment(pt, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def sample_segment(a, b, step=2.0):
    n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


# ======================================================================
# Input loading / validation (runs before connecting)
# ======================================================================
def load_waypoints(path):
    """Read 4 waypoints from CSV (name,lat,lon) or a Mission Planner QGC WPL .waypoints file."""
    wps = []
    with open(path, encoding="utf-8-sig", newline="") as f:
        first = f.readline()
        if first.startswith("QGC WPL"):
            rows = []
            for line in f:
                parts = line.strip().split("\t")
                if len(parts) >= 12 and parts[3] == "16" and parts[0] != "0":
                    rows.append((chr(ord("A") + len(rows)), parts[8], parts[9]))
        else:
            f.seek(0)
            rows = [row for row in csv.reader(f)
                    if row and not row[0].strip().startswith("#")]
            if rows and [field.strip().lower() for field in rows[0]] == ["name", "lat", "lon"]:
                rows.pop(0)
        for row in rows:
            if len(row) != 3 or not row[0].strip():
                raise ValueError(f"bad line (need name,lat,lon): {row}")
            try:
                lat, lon = float(row[1]), float(row[2])
            except ValueError as exc:
                raise ValueError(f"non-numeric coordinate in line: {row}") from exc
            if not (math.isfinite(lat) and math.isfinite(lon)) or abs(lat) > 90 or abs(lon) > 180:
                raise ValueError(f"coordinate out of range: {row}")
            wps.append((row[0].strip(), lat, lon))
    if len(wps) != 4:
        raise ValueError(f"exactly 4 waypoints required, found {len(wps)}")
    if [name.upper() for name, _, _ in wps] != ["A", "B", "C", "D"]:
        raise ValueError("waypoint rows must be named A, B, C, D in that order")
    return wps


def validate_inputs(wps, laps, radius):
    """Return list of (ok, message) checks for waypoints, laps and radius."""
    results = []
    ok = isinstance(laps, int) and not isinstance(laps, bool) and 1 <= laps <= MAX_LAPS
    results.append((ok, f"Laps = {laps} (integer 1-{MAX_LAPS})"))
    ok = isinstance(radius, (int, float)) and math.isfinite(radius) and RADIUS_MIN_M <= radius <= RADIUS_MAX_M
    results.append((ok, f"Acceptance radius = {radius} m ({RADIUS_MIN_M}-{RADIUS_MAX_M} m)"))

    far = [n for n, la, lo in wps if dist_m(HOME_LAT, HOME_LON, la, lo) > MAX_WP_DIST_M]
    results.append((not far, "Waypoints within %.0f m of HOME%s" % (MAX_WP_DIST_M, f" (too far: {far})" if far else "")))

    min_sep, pair = float("inf"), None
    for i in range(4):
        for j in range(i + 1, 4):
            d = dist_m(wps[i][1], wps[i][2], wps[j][1], wps[j][2])
            if d < min_sep:
                min_sep, pair = d, (wps[i][0], wps[j][0])
    need = max(MIN_WP_SEPARATION_M, 2 * radius if isinstance(radius, (int, float)) else 0)
    results.append((min_sep >= need, f"Waypoints distinct: closest pair {pair} = {min_sep:.1f} m (need >= {need:.1f} m)"))
    return results


# ======================================================================
# Vehicle link
# ======================================================================
class Vehicle:
    def __init__(self, conn):
        self.m = mavutil.mavlink_connection(conn, source_system=1,
                                            source_component=SRC_COMPONENT, retries=1)
        self.ts = None
        self.tc = None
        self.t0 = time.monotonic()
        self.last_hb = 0.0
        self.last_own_hb = 0.0
        self.hb = None
        self.pos = None
        self.gps = None
        self.sys = None
        self.ekf = None
        self.ext = None
        self.home = None
        self.fence_status = None
        self.acks = {}
        self.params = {}
        self.prearm_msgs = []
        self.mission_count = None
        self.mission_items = {}
        self.received_at = {}
        self.simulation_verified = False
        self.status_send_failed = False

    # ---------- message handling ----------
    def _from_vehicle(self, msg):
        return msg.get_srcSystem() == self.ts and msg.get_srcComponent() == self.tc

    def handle(self, msg):
        t = msg.get_type()
        if t == "BAD_DATA":
            return
        if t == "HEARTBEAT" and self._from_vehicle(msg):
            self.hb, self.last_hb = msg, time.monotonic()
        elif not self._from_vehicle(msg):
            return
        elif t == "GLOBAL_POSITION_INT":
            self.pos = msg
        elif t == "GPS_RAW_INT":
            self.gps = msg
        elif t == "SYS_STATUS":
            self.sys = msg
        elif t == "EKF_STATUS_REPORT":
            self.ekf = msg
        elif t == "EXTENDED_SYS_STATE":
            self.ext = msg
        elif t == "HOME_POSITION":
            self.home = msg
        elif t == "FENCE_STATUS":
            self.fence_status = msg
        elif t == "COMMAND_ACK":
            self.acks[msg.command] = msg.result
        elif t == "PARAM_VALUE":
            name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode()
            self.params[name.strip("\x00")] = msg.param_value
        elif t == "MISSION_COUNT" and getattr(msg, "mission_type", 0) == FENCE_MISSION and self._for_script(msg):
            self.mission_count = msg.count
        elif t == "MISSION_ITEM_INT" and getattr(msg, "mission_type", 0) == FENCE_MISSION and self._for_script(msg):
            self.mission_items[msg.seq] = msg
        elif t == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="ignore")
            text = text.strip("\x00").strip()
            if text.lower().startswith("prearm") or text.lower().startswith("arm"):
                if text not in self.prearm_msgs:
                    self.prearm_msgs.append(text)
        self.received_at[t] = time.monotonic()

    def _for_script(self, msg):
        return msg.target_system == self.ts and msg.target_component == SRC_COMPONENT

    def fresh(self, name):
        return time.monotonic() - self.received_at.get(name, -math.inf) < TELEMETRY_TIMEOUT_S

    def pump(self, seconds=0.1):
        """Read and process all incoming messages for `seconds`."""
        end = time.monotonic() + seconds
        while True:
            msg = self.m.recv_match(blocking=True, timeout=max(0.01, end - time.monotonic()))
            if msg is not None:
                self.handle(msg)
            if self.simulation_verified and time.monotonic() - self.last_own_hb > 1.0:
                self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_own_hb = time.monotonic()
            if time.monotonic() >= end:
                break

    # ---------- connection ----------
    def wait_vehicle(self, timeout=30):
        """Wait for a heartbeat from the ArduCopter autopilot (ignore GCS heartbeats)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if (msg and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                    and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1):
                self.ts, self.tc = msg.get_srcSystem(), msg.get_srcComponent()
                self.m.target_system, self.m.target_component = self.ts, self.tc
                self.m.mav.srcSystem = self.ts
                self.hb, self.last_hb = msg, time.monotonic()
                return True
        return False

    def request_streams(self):
        rates = {  # message id : Hz
            33: 5,    # GLOBAL_POSITION_INT
            24: 2,    # GPS_RAW_INT
            1: 2,     # SYS_STATUS
            193: 2,   # EKF_STATUS_REPORT
            245: 2,   # EXTENDED_SYS_STATE
            162: 1,   # FENCE_STATUS
        }
        for mid, hz in rates.items():
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mid, int(1e6 / hz), wait=False)
            self.pump(0.05)

    # ---------- commands ----------
    def command(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, wait=True, timeout=3):
        self.acks.pop(cmd, None)
        self.m.mav.command_long_send(self.ts, self.tc, cmd, 0, p1, p2, p3, p4, p5, p6, p7)
        if not wait:
            return None
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump(0.1)
            if cmd in self.acks:
                return self.acks[cmd]
        return None

    def get_param(self, name, retries=2):
        for _ in range(retries):
            self.params.pop(name, None)
            self.m.mav.param_request_read_send(self.ts, self.tc, name.encode(), -1)
            end = time.monotonic() + 2
            while time.monotonic() < end:
                self.pump(0.1)
                if name in self.params:
                    value = self.params[name]
                    return value if math.isfinite(value) else None
        return None

    def request_home(self, timeout=10):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 242, wait=False)
            self.pump(1.0)
            if self.home is not None:
                return self.home
        return None

    def download_fence(self):
        """Download fence items (mission_type = FENCE) from the vehicle."""
        self.mission_count, self.mission_items = None, {}
        for _ in range(3):
            self.m.mav.mission_request_list_send(self.ts, self.tc, mission_type=FENCE_MISSION)
            end = time.monotonic() + 3
            while time.monotonic() < end and self.mission_count is None:
                self.pump(0.1)
            if self.mission_count is not None:
                break
        if self.mission_count is None:
            return None
        for seq in range(self.mission_count):
            for _ in range(5):
                self.m.mav.mission_request_int_send(self.ts, self.tc, seq, mission_type=FENCE_MISSION)
                end = time.monotonic() + 1.5
                while time.monotonic() < end and seq not in self.mission_items:
                    self.pump(0.05)
                if seq in self.mission_items:
                    break
            if seq not in self.mission_items:
                return None
        self.m.mav.mission_ack_send(self.ts, self.tc, mavutil.mavlink.MAV_MISSION_ACCEPTED,
                                    mission_type=FENCE_MISSION)
        return [self.mission_items[i] for i in range(self.mission_count)]

    def set_mode(self, mode, timeout=5):
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                     mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, wait=False)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump(0.2)
            if self.mode() == mode:
                return True
        return False

    def goto(self, lat, lon, alt):
        self.m.mav.set_position_target_global_int_send(
            int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF, self.ts, self.tc,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000110111111000,             # use position only (ignore vel/acc/yaw)
            int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)

    # ---------- state ----------
    def armed(self):
        return bool(self.hb and self.hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def mode(self):
        return self.hb.custom_mode if self.hb else None

    def latlon(self):
        return (self.pos.lat / 1e7, self.pos.lon / 1e7) if self.pos else (None, None)

    def rel_alt(self):
        return self.pos.relative_alt / 1000.0 if self.pos else None

    def link_ok(self):
        return time.monotonic() - self.last_hb < HEARTBEAT_TIMEOUT_S

    def battery(self):
        return self.sys.battery_remaining if self.sys else -1

    def sensor_flags(self, bit):
        if not self.sys:
            return False, False, False
        return (bool(self.sys.onboard_control_sensors_present & bit),
                bool(self.sys.onboard_control_sensors_enabled & bit),
                bool(self.sys.onboard_control_sensors_health & bit))


# ======================================================================
# Logging: terminal + Mission Planner Messages tab
# ======================================================================
V = None  # global Vehicle, set in main()


def log(text, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
    print(text, flush=True)
    if V is None or not V.simulation_verified:
        return
    # Standalone records display on older Mission Planner releases that do
    # not join MAVLink 2 STATUSTEXT chunks into a single message.
    message = text.encode("ascii", "replace")
    for i in range(0, len(message), 45):
        try:
            V.m.mav.statustext_send(severity, b"MSN: " + message[i:i + 45])
        except OSError as exc:
            if not V.status_send_failed:
                print(f"[WARN] Could not send Mission Planner status text: {exc}", flush=True)
                V.status_send_failed = True
            break


def check(ok, text):
    sev = mavutil.mavlink.MAV_SEVERITY_INFO if ok else mavutil.mavlink.MAV_SEVERITY_ERROR
    log(f"[{'PASS' if ok else 'FAIL'}] {text}", sev)
    return ok


# ======================================================================
# Preflight
# ======================================================================
def read_rtl_settings():
    """Read RTL heights in metres on both current and legacy Copter versions."""
    pairs = (("RTL_ALT_M", "RTL_ALT"), ("RTL_ALT_FINAL_M", "RTL_ALT_FINAL"),
             ("RTL_CLIMB_MIN_M", "RTL_CLIMB_MIN"))
    meters = [V.get_param(modern, retries=1) for modern, _ in pairs]
    if meters[0] is None:
        legacy = [V.get_param(old, retries=1) for _, old in pairs]
        meters = [value / 100 if value is not None else None for value in legacy]
    return meters


def parse_fence(items):
    """Read and validate the downloaded MAVLink polygon and circle records."""
    mav = mavutil.mavlink
    polygon_commands = (mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                        mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)
    circle_commands = (mav.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                       mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)
    incl_polys, excl_polys, incl_circles, excl_circles = [], [], [], []

    def coordinates(item):
        lat, lon = item.x / 1e7, item.y / 1e7
        if abs(lat) > 90 or abs(lon) > 180:
            raise ValueError("invalid fence coordinates")
        return lat, lon

    i = 0
    while i < len(items):
        it = items[i]
        if it.command in polygon_commands:
            if not math.isfinite(it.param1) or not float(it.param1).is_integer():
                raise ValueError("invalid fence vertex count")
            n = int(it.param1)
            group = items[i:i + n]
            if n < 3 or len(group) != n or any(
                vertex.command != it.command or vertex.param1 != it.param1 for vertex in group
            ):
                raise ValueError("incomplete or inconsistent fence polygon")
            verts = [coordinates(vertex) for vertex in group]
            xy = [to_xy(*vertex) for vertex in verts]
            doubled_area = sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(xy, xy[1:] + xy[:1]))
            if len(set(verts)) != n or math.isclose(doubled_area, 0.0, abs_tol=1e-6):
                raise ValueError("degenerate fence polygon")
            (incl_polys if it.command == polygon_commands[0] else excl_polys).append(verts)
            i += n
            continue
        if it.command in circle_commands:
            if not math.isfinite(it.param1) or it.param1 <= 0:
                raise ValueError("invalid fence circle radius")
            (incl_circles if it.command == circle_commands[0] else excl_circles).append(
                (*coordinates(it), it.param1)
            )
        elif it.command != mav.MAV_CMD_NAV_FENCE_RETURN_POINT:
            raise ValueError(f"unrecognised fence command {it.command}")
        i += 1
    return incl_polys, excl_polys, incl_circles, excl_circles


def fence_checks(wps, radius):
    """Validate the enabled fence and the mission's planned flight paths."""
    ftype = V.get_param("FENCE_TYPE")
    if not check(ftype in (4, 5, 6, 7), f"Polygon fence in use (FENCE_TYPE={ftype})"):
        return False
    ftype = int(ftype)
    names = ["FENCE_MARGIN", "FENCE_ACTION", "RTL_ALT_TYPE", "RALLY_TOTAL"]
    if ftype & 1:
        names.append("FENCE_ALT_MAX")
    if ftype & 2:
        names.append("FENCE_RADIUS")
    p = {name: V.get_param(name) for name in names}
    missing = [name for name, value in p.items() if value is None]
    if missing:
        return check(False, f"Could not read parameters: {', '.join(missing)}")

    present, enabled, healthy = V.sensor_flags(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE)
    breached = V.fence_status is not None and V.fence_status.breach_status
    ok_all = check(V.fresh("SYS_STATUS") and present and enabled and healthy and not breached,
                   "Fence active and healthy in vehicle telemetry")
    ok_all &= check(p["FENCE_ACTION"] in (1, 2, 3, 4, 5), f"Fence breach action set ({p['FENCE_ACTION']:g})")
    ok_all &= check(p["FENCE_MARGIN"] >= 0, f"Fence margin {p['FENCE_MARGIN']:g} m")
    rtl_alt, rtl_final, rtl_climb = read_rtl_settings()
    valid_rtl = rtl_alt is not None and rtl_alt >= 0 and rtl_climb is not None and rtl_climb >= 0
    ok_all &= check(valid_rtl and p["RTL_ALT_TYPE"] == 0, "RTL altitudes are valid and relative to HOME")
    ok_all &= check(rtl_final == 0 and p["RALLY_TOTAL"] == 0, "RTL configured to land at HOME")
    if ftype & 1:
        amax = p["FENCE_ALT_MAX"]
        ok_all &= check(amax >= TAKEOFF_ALT_M + FENCE_ALT_MARGIN_M, f"Fence ceiling {amax:g} m has mission clearance")
        rtl_peak = max(rtl_alt, TAKEOFF_ALT_M + ALT_TOLERANCE_M + rtl_climb) if valid_rtl else math.inf
        ok_all &= check(rtl_peak <= amax - max(5.0, p["FENCE_MARGIN"]),
                        f"RTL upper altitude {rtl_peak:g} m clears fence ceiling")

    items = V.download_fence()
    if items is None:
        return check(False, "Could not download fence from vehicle")
    try:
        incl_polys, excl_polys, incl_circles, excl_circles = parse_fence(items)
    except ValueError as exc:
        return check(False, f"Invalid fence: {exc}")
    ok_all &= check(bool(incl_polys), "Inclusion polygon uploaded in Mission Planner")
    log(f"Fence downloaded: {len(incl_polys)} inclusion polygon(s), {len(incl_circles)} inclusion circle(s)")
    with (SCRIPT_DIR / "fence_downloaded.txt").open("w", encoding="utf-8") as f:
        f.write("# Fence downloaded from vehicle by mission.py\n")
        for label, polygons in (("Inclusion", incl_polys), ("Exclusion", excl_polys)):
            for k, poly in enumerate(polygons, 1):
                f.write(f"# {label} polygon {k}\n")
                for la, lo in poly:
                    f.write(f"{la:.7f},{lo:.7f}\n")
        for label, circles in (("Inclusion", incl_circles), ("Exclusion", excl_circles)):
            for la, lo, r in circles:
                f.write(f"# {label} circle: {la:.7f},{lo:.7f} radius {r:.1f} m\n")

    home = to_xy(V.home.latitude / 1e7, V.home.longitude / 1e7)
    launch = to_xy(*V.latlon())
    pts = [to_xy(la, lo) for _, la, lo in wps]
    path = sample_segment(launch, pts[0])
    for k in range(4):
        path += sample_segment(pts[k], pts[(k + 1) % 4])
    rtl_routes = []
    for s in path:
        rtl_routes += sample_segment(s, home)
    all_pts = path + rtl_routes
    need = max(FENCE_CLEARANCE_M, radius + p["FENCE_MARGIN"])
    # Samples are at most 2 m apart along every leg. The added metre
    # accounts for any point between consecutive samples.
    sampled_need = need + 1.0

    for poly_ll in incl_polys:
        poly = [to_xy(la, lo) for la, lo in poly_ll]
        inside = all(point_in_polygon(q, poly) for q in all_pts)
        ok_all &= check(inside, "HOME, all waypoints, legs and RTL routes inside fence polygon")
        if inside:
            clr = min(dist_to_polygon_edge(q, poly) for q in all_pts)
            ok_all &= check(clr >= sampled_need,
                            f"Fence edge clearance at least {clr - 1:.1f} m (need {need:.1f} m)")
    for la, lo, r in incl_circles:
        c = to_xy(la, lo)
        worst = max(math.hypot(q[0] - c[0], q[1] - c[1]) for q in all_pts)
        ok_all &= check(worst <= r - sampled_need, f"Path within inclusion circle ({worst:.0f} m of {r:.0f} m)")
    if ftype & 2:
        worst = max(math.hypot(q[0] - home[0], q[1] - home[1]) for q in all_pts)
        ok_all &= check(worst <= p["FENCE_RADIUS"] - sampled_need,
                        f"Path within FENCE_RADIUS ({worst:.0f} m of {p['FENCE_RADIUS']:.0f} m)")
    for poly_ll in excl_polys:
        poly = [to_xy(la, lo) for la, lo in poly_ll]
        ok_all &= check(all(not point_in_polygon(q, poly) and dist_to_polygon_edge(q, poly) >= sampled_need
                            for q in all_pts), "Path clears exclusion polygon")
    for la, lo, r in excl_circles:
        c = to_xy(la, lo)
        closest = min(math.hypot(q[0] - c[0], q[1] - c[1]) for q in all_pts)
        ok_all &= check(closest >= r + sampled_need, "Path clears exclusion circle")
    return ok_all


def preflight(wps, laps, radius):
    log("===== PREFLIGHT CHECKS =====")
    ok_all = True

    # 1. Inputs
    for ok, text in validate_inputs(wps, laps, radius):
        ok_all &= check(ok, text)
    if not ok_all:
        log("===== PREFLIGHT FAILED =====", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        return False

    # 2. Connection + vehicle type
    ok_all &= check(V.link_ok(), f"Active MAVLink connection (sys {V.ts}, comp {V.tc})")
    ok_all &= check(V.hb.type == mavutil.mavlink.MAV_TYPE_QUADROTOR, f"Vehicle is a quadcopter (MAV_TYPE={V.hb.type})")
    ok_all &= check(not V.armed(), "Vehicle is disarmed")
    ok_all &= check(V.simulation_verified, "SITL identity verified (SIM_SPEEDUP returned)")
    fence_enable = V.get_param("FENCE_ENABLE")
    ok_all &= check(fence_enable == 1, f"Geofence enabled (FENCE_ENABLE={fence_enable})")
    if not ok_all:
        log("===== PREFLIGHT FAILED =====", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        return False

    skip_checks = V.get_param("ARMING_SKIPCHK", retries=1)
    if skip_checks is None:
        checks_enabled = V.get_param("ARMING_CHECK", retries=1) == 1
    else:
        checks_enabled = skip_checks == 0
    ok_all &= check(checks_enabled, "Autopilot arming checks are enabled")

    # 3. Wait for GPS, EKF and pre-arm checks to settle
    log(f"Waiting up to {PREARM_WAIT_S} s for GPS/EKF/pre-arm ...")
    end = time.monotonic() + PREARM_WAIT_S
    mav = mavutil.mavlink
    prearm_bit = mav.MAV_SYS_STATUS_PREARM_CHECK
    ekf_need = mav.EKF_ATTITUDE | mav.EKF_VELOCITY_HORIZ | mav.EKF_POS_HORIZ_ABS | mav.EKF_POS_VERT_ABS
    gps_ok = ekf_ok = prearm_ok = False
    while time.monotonic() < end and V.link_ok():
        V.pump(0.5)
        gps_ok = (V.fresh("GPS_RAW_INT") and V.gps.fix_type >= 3
                  and MIN_GPS_SATS <= V.gps.satellites_visible < 255)
        ekf_ok = (V.fresh("EKF_STATUS_REPORT") and (V.ekf.flags & ekf_need) == ekf_need
                  and not (V.ekf.flags & mav.EKF_CONST_POS_MODE))
        pres, enabled, health = V.sensor_flags(prearm_bit)
        prearm_ok = V.fresh("SYS_STATUS") and pres and enabled and health
        if gps_ok and ekf_ok and prearm_ok and V.fresh("GLOBAL_POSITION_INT"):
            break

    g = V.gps
    ok_all &= check(gps_ok,
                    f"GPS 3D fix (fix={g.fix_type if g else 'none'}, sats={g.satellites_visible if g else 0})")
    ok_all &= check(ekf_ok, "EKF position estimate healthy")
    ok_all &= check(prearm_ok, "No active pre-arm failures (vehicle ready to arm)")
    if not prearm_ok:
        for t in V.prearm_msgs[-5:]:
            log(f"   reason: {t}", mavutil.mavlink.MAV_SEVERITY_ERROR)

    # 4. HOME position
    h = V.request_home()
    position_ok = V.fresh("GLOBAL_POSITION_INT")
    ok_all &= check(position_ok, "Current vehicle position received")
    if h is None:
        ok_all &= check(False, "HOME position received from vehicle")
    else:
        hlat, hlon = h.latitude / 1e7, h.longitude / 1e7
        d = dist_m(hlat, hlon, HOME_LAT, HOME_LON)
        ok_all &= check(d <= HOME_TOLERANCE_M,
                        f"SITL HOME {hlat:.6f},{hlon:.6f} is {d:.1f} m from required HOME")
        lat, lon = V.latlon()
        if position_ok:
            d2 = dist_m(lat, lon, hlat, hlon)
            ok_all &= check(d2 <= HOME_TOLERANCE_M, f"Vehicle sitting at HOME ({d2:.1f} m away)")
    on_ground = V.fresh("EXTENDED_SYS_STATE") and V.ext.landed_state == mav.MAV_LANDED_STATE_ON_GROUND
    ok_all &= check(on_ground, "Vehicle on the ground")

    # 5. Battery
    b = V.battery()
    if b < 0:
        log("Battery percentage unavailable from SITL")
    else:
        ok_all &= check(b >= MIN_BATTERY_PCT, f"Battery {b}% (need >= {MIN_BATTERY_PCT}%)")

    # 6. Geofence + RTL configuration
    if h is not None and position_ok:
        ok_all &= fence_checks(wps, radius)
    else:
        ok_all &= check(False, "Fence validation needs HOME and current position")
    ok_all &= check(V.link_ok() and V.fresh("GLOBAL_POSITION_INT") and not V.armed(),
                    "Active link and vehicle still disarmed after checks")

    log("===== PREFLIGHT %s =====" % ("PASSED" if ok_all else "FAILED"),
        mavutil.mavlink.MAV_SEVERITY_INFO if ok_all else mavutil.mavlink.MAV_SEVERITY_CRITICAL)
    return ok_all


# ======================================================================
# Flight
# ======================================================================
class Abort(Exception):
    pass


def safety_monitor(expect_mode=GUIDED):
    """Raise Abort if anything unsafe happens while the script is in control."""
    if not V.link_ok():
        raise Abort("Lost heartbeat from vehicle")
    if not V.armed():
        raise Abort("Vehicle disarmed unexpectedly")
    if V.mode() != expect_mode:
        raise Abort(f"Mode changed to {MODES.get(V.mode(), V.mode())} - handing control back")
    if V.fence_status is not None and V.fence_status.breach_status:
        raise Abort("Geofence breach reported")
    if not V.fresh("GLOBAL_POSITION_INT"):
        raise Abort("Current vehicle position no longer available")
    b = V.battery()
    if 0 <= b < RTL_BATTERY_PCT:
        raise Abort(f"Battery low ({b}%)")


def arm_and_takeoff():
    if not V.set_mode(GUIDED):
        raise Abort("Could not switch to GUIDED")
    if not V.link_ok() or V.armed() or not V.fresh("SYS_STATUS"):
        raise Abort("Vehicle state changed before arming")
    if not all(V.sensor_flags(mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)):
        raise Abort("Vehicle pre-arm checks are no longer healthy")
    if not all(V.sensor_flags(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE)):
        raise Abort("Fence is no longer enabled and healthy")
    log("Mode GUIDED. Arming ...")
    res = V.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 0, timeout=5)  # p2=0: no force
    end = time.monotonic() + 10
    while time.monotonic() < end and not V.armed():
        V.pump(0.2)
    if res != mavutil.mavlink.MAV_RESULT_ACCEPTED or not V.armed():
        raise Abort(f"Arming rejected by vehicle (ack={res})")
    log("Armed")

    res = V.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=TAKEOFF_ALT_M)
    if res != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        raise Abort(f"Takeoff rejected (ack={res})")
    log(f"Taking off to {TAKEOFF_ALT_M:.0f} m")
    end, last = time.monotonic() + 90, 0
    while True:
        V.pump(0.2)
        safety_monitor()
        alt = V.rel_alt() or 0
        if time.monotonic() - last > 3:
            log(f"Takeoff altitude {alt:.1f} m")
            last = time.monotonic()
        if alt >= TAKEOFF_ALT_M - 1.0:
            break
        if time.monotonic() > end:
            raise Abort("Takeoff timeout")
    log(f"Reached {V.rel_alt():.1f} m")


def fly_to(name, lat, lon, radius):
    la0, lo0 = V.latlon()
    timeout = dist_m(la0, lo0, lat, lon) / 2.0 + 60       # generous: >= 2 m/s average
    V.goto(lat, lon, TAKEOFF_ALT_M)
    start = last_send = last_print = time.monotonic()
    while True:
        V.pump(0.2)
        safety_monitor()
        la, lo = V.latlon()
        d = dist_m(la, lo, lat, lon)
        alt_err = abs((V.rel_alt() or 0) - TAKEOFF_ALT_M)
        if d <= radius and alt_err <= ALT_TOLERANCE_M:
            return d
        if time.monotonic() - last_send > 2:                    # refresh target
            V.goto(lat, lon, TAKEOFF_ALT_M)
            last_send = time.monotonic()
        if time.monotonic() - last_print > 3:
            log(f"{name}: {d:.1f} m to go, altitude {V.rel_alt():.1f} m")
            last_print = time.monotonic()
        if time.monotonic() - start > timeout:
            raise Abort(f"Timeout flying to {name}")


def rtl_and_land():
    if V.mode() != RTL and not V.set_mode(RTL):
        return check(False, "Could not switch to RTL")
    log("RTL engaged - returning to HOME")
    end, last = time.monotonic() + 300, 0
    landed = False
    while time.monotonic() < end:
        V.pump(0.3)
        if not V.link_ok():
            log("Lost heartbeat during RTL", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
            return False
        if V.armed() and V.mode() != RTL:
            return check(False, f"RTL interrupted by mode {MODES.get(V.mode(), V.mode())}")
        if V.fresh("GLOBAL_POSITION_INT") and time.monotonic() - last > 4:
            la, lo = V.latlon()
            log(f"RTL: {dist_m(la, lo, HOME_LAT, HOME_LON):.1f} m from HOME, alt {V.rel_alt():.1f} m")
            last = time.monotonic()
        landed = V.fresh("EXTENDED_SYS_STATE") and V.ext.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        if not V.armed() and landed:
            break
    ok1 = check(not V.armed(), "Vehicle disarmed")
    ok2 = check(landed, "On-ground landing state confirmed")
    if not V.fresh("GLOBAL_POSITION_INT"):
        return check(False, "Landing position unavailable")
    la, lo = V.latlon()
    d = dist_m(la, lo, HOME_LAT, HOME_LON)
    ok3 = check(d <= LAND_TOLERANCE_M, f"Final position {d:.1f} m from HOME")
    return ok1 and ok2 and ok3


# ======================================================================
# Main
# ======================================================================
def main():
    global V
    ap = argparse.ArgumentParser(description="Autonomous quadcopter mission (ArduCopter SITL)")
    ap.add_argument("--connect", default=CONNECTION)
    ap.add_argument("--waypoints", default=WAYPOINT_FILE)
    ap.add_argument("--laps", type=int, default=NUM_LAPS)
    ap.add_argument("--radius", type=float, default=ACCEPT_RADIUS_M)
    ap.add_argument("--preflight-only", action="store_true",
                    help="run the complete preflight checks without arming")
    args = ap.parse_args()

    try:
        endpoint = local_endpoint(args.connect)
        V = Vehicle(endpoint)
    except (ValueError, OSError) as exc:
        check(False, f"SITL connection: {exc}")
        return 1

    try:
        if not V.wait_vehicle():
            check(False, f"No autopilot heartbeat on {endpoint}")
            return 1
        # Unconfigured SITL reports -1 for this parameter. Its presence is
        # what distinguishes the simulation build from physical firmware.
        if V.get_param("SIM_SPEEDUP") is None:
            check(False, "SITL identity parameter SIM_SPEEDUP unavailable; arming blocked")
            return 1
        V.simulation_verified = True
        V.pump(0.2)
        log(f"Connected to ArduCopter SITL (system {V.ts}, {endpoint})")
        return run_mission(args)
    except OSError as exc:
        check(False, f"SITL connection or local file error: {exc}")
        return 1
    finally:
        V.m.close()
        V = None


def run_mission(args):
    mav = mavutil.mavlink
    try:
        wps = load_waypoints(args.waypoints)
    except (ValueError, OSError, csv.Error) as exc:
        check(False, f"Waypoint file: {exc}")
        log("Preflight FAILED - arming blocked", mav.MAV_SEVERITY_CRITICAL)
        return 2

    V.request_streams()
    V.pump(2.0)
    for n, la, lo in wps:
        log(f"WP {n}: {la:.7f}, {lo:.7f}")
    if not preflight(wps, args.laps, args.radius):
        log("Preflight FAILED - arming blocked", mav.MAV_SEVERITY_CRITICAL)
        return 2
    if args.preflight_only:
        log("Preflight-only run complete. Vehicle remains disarmed.")
        return 0

    ok = False
    try:
        arm_and_takeoff()
        for lap in range(1, args.laps + 1):
            log(f"--- Lap {lap}/{args.laps} ---")
            for n, la, lo in wps:
                d = fly_to(n, la, lo, args.radius)
                log(f"Lap {lap}: reached {n} ({d:.1f} m <= {args.radius} m)")
            log(f"Lap {lap}/{args.laps} complete")
        log("All laps complete")
        ok = rtl_and_land()
    except (Abort, OSError) as exc:
        log(f"ABORT: {exc}", mav.MAV_SEVERITY_CRITICAL)
        if V.armed() and V.link_ok() and V.mode() in (GUIDED, RTL):
            rtl_and_land()
    except KeyboardInterrupt:
        log("Interrupted by user", mav.MAV_SEVERITY_WARNING)
        if V.armed() and V.link_ok() and V.mode() in (GUIDED, RTL):
            rtl_and_land()
        return 3

    log("MISSION COMPLETE" if ok else "MISSION ENDED WITH ERRORS",
        mav.MAV_SEVERITY_NOTICE if ok else mav.MAV_SEVERITY_ERROR)
    V.pump(1.0)
    return 0 if ok else 4


if __name__ == "__main__":
    sys.exit(main())
