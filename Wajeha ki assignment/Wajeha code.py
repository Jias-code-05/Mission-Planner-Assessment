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

import os
os.environ.setdefault("MAVLINK20", "1")      # MAVLink 2 (needed for fence download)

import argparse
import csv
import math
import sys
import time

from pymavlink import mavutil

# ======================================================================
# CONFIGURATION  (edit here, or override with command-line arguments)
# ======================================================================
CONNECTION      = "udp:127.0.0.1:14551"  # first choice (Mission Planner MAVLink mirror)
# Tried in order if the first one has no heartbeat
CANDIDATE_CONNECTIONS = [
    "udp:127.0.0.1:14551",   # Mission Planner MAVLink mirror / mentor's setup
    "tcp:127.0.0.1:5762",    # Mission Planner SITL spare port
    "tcp:127.0.0.1:5763",
    "udp:127.0.0.1:14550",
    "tcp:127.0.0.1:5760",    # Mission Planner's own link (may refuse a second client)
]
WAYPOINT_FILE   = "waypoints.csv"        # editable input waypoint file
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
SRC_SYSTEM    = 1
SRC_COMPONENT = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER   # 191

# ArduCopter flight modes
MODES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
GUIDED, RTL = 4, 6

EARTH_R = 6378137.0


# ======================================================================
# Geometry helpers
# ======================================================================
def dist_m(lat1, lon1, lat2, lon2):
    """Great-circle (haversine) distance in metres."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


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
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


# ======================================================================
# Input loading / validation (runs before connecting)
# ======================================================================
def load_waypoints(path):
    """Read 4 waypoints from CSV (name,lat,lon) or a Mission Planner QGC WPL .waypoints file."""
    if not os.path.isfile(path):
        raise ValueError(f"waypoint file not found: {path}")
    wps = []
    with open(path) as f:
        first = f.readline()
    if first.startswith("QGC WPL"):                      # Mission Planner .waypoints file
        with open(path) as f:
            lines = f.read().splitlines()[1:]
        for line in lines:
            parts = line.split("\t")
            if len(parts) >= 12 and parts[3] == "16" and parts[0] != "0":   # skip home (index 0)
                wps.append((chr(ord("A") + len(wps)), float(parts[8]), float(parts[9])))
        if len(wps) != 4:
            raise ValueError(f"exactly 4 waypoints required, found {len(wps)}")
        return wps
    with open(path, newline="") as f:
        for row in csv.reader(f):
            if not row or not row[0].strip() or row[0].strip().startswith("#"):
                continue
            if row[0].strip().lower() == "name":
                continue
            if len(row) < 3:
                raise ValueError(f"bad line (need name,lat,lon): {row}")
            name = row[0].strip()
            try:
                lat, lon = float(row[1]), float(row[2])
            except ValueError:
                raise ValueError(f"non-numeric coordinate in line: {row}")
            if not (math.isfinite(lat) and math.isfinite(lon)) or abs(lat) > 90 or abs(lon) > 180:
                raise ValueError(f"coordinate out of range: {row}")
            wps.append((name, lat, lon))
    if len(wps) != 4:
        raise ValueError(f"exactly 4 waypoints required, found {len(wps)}")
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
        self.m = mavutil.mavlink_connection(conn, source_system=SRC_SYSTEM,
                                            source_component=SRC_COMPONENT, autoreconnect=True)
        self.ts = None
        self.tc = None
        self.t0 = time.time()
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
        self.param_count = None

    # ---------- message handling ----------
    def _from_vehicle(self, msg):
        return msg.get_srcSystem() == self.ts and msg.get_srcComponent() == self.tc

    def handle(self, msg):
        t = msg.get_type()
        if t == "BAD_DATA":
            return
        if t == "HEARTBEAT" and self._from_vehicle(msg):
            self.hb, self.last_hb = msg, time.time()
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
            self.param_count = msg.param_count
        elif t == "MISSION_COUNT" and getattr(msg, "mission_type", 0) == 1:
            self.mission_count = msg.count
        elif t == "MISSION_ITEM_INT" and getattr(msg, "mission_type", 0) == 1:
            self.mission_items[msg.seq] = msg
        elif t == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="ignore")
            text = text.strip("\x00").strip()
            if text.lower().startswith("prearm") or text.lower().startswith("arm"):
                if text not in self.prearm_msgs:
                    self.prearm_msgs.append(text)
                print(f"   [vehicle] {text}")

    def pump(self, seconds=0.1):
        """Read and process all incoming messages for `seconds`."""
        end = time.time() + seconds
        while True:
            msg = self.m.recv_match(blocking=True, timeout=max(0.01, end - time.time()))
            if msg is not None:
                self.handle(msg)
            if time.time() - self.last_own_hb > 1.0:
                self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_own_hb = time.time()
            if time.time() >= end:
                break

    # ---------- connection ----------
    def wait_vehicle(self, timeout=30):
        """Wait for a heartbeat from the ArduCopter autopilot (ignore GCS heartbeats)."""
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if msg and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA \
                    and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.ts, self.tc = msg.get_srcSystem(), msg.get_srcComponent()
                self.m.target_system, self.m.target_component = self.ts, self.tc
                self.hb, self.last_hb = msg, time.time()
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
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.1)
            if cmd in self.acks:
                return self.acks[cmd]
        return None

    def get_param(self, name, retries=3):
        for _ in range(retries):
            self.params.pop(name, None)
            self.m.mav.param_request_read_send(self.ts, self.tc, name.encode(), -1)
            end = time.time() + 2
            while time.time() < end:
                self.pump(0.1)
                if name in self.params:
                    return self.params[name]
        return None

    def fetch_all_params(self, timeout=40):
        """Download the full parameter list (used when a parameter name is not found)."""
        if getattr(self, "_all_fetched", False):
            return
        log("Fetching full parameter list ...")
        self.param_count = None
        self.m.mav.param_request_list_send(self.ts, self.tc)
        end = time.time() + timeout
        last_n, last_change = 0, time.time()
        while time.time() < end:
            self.pump(0.2)
            n = len(self.params)
            if n != last_n:
                last_n, last_change = n, time.time()
            if self.param_count and n >= self.param_count:
                break
            if n > 50 and time.time() - last_change > 3:
                break
        self._all_fetched = True
        log(f"Received {len(self.params)} parameters")

    def get_param_any(self, options):
        """options: list of (name, scale_to_metres). Returns (value_in_m, name) or (None, None)."""
        for name, scale in options:
            v = self.get_param(name, retries=2)
            if v is not None:
                return float(v) * scale, name
        self.fetch_all_params()
        for name, scale in options:
            if name in self.params:
                return float(self.params[name]) * scale, name
        return None, None

    def request_home(self, timeout=10):
        end = time.time() + timeout
        while time.time() < end:
            self.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 242, wait=False)
            self.pump(1.0)
            if self.home is not None:
                return self.home
        return None

    def download_fence(self, timeout=10):
        """Download fence items (mission_type = FENCE) from the vehicle."""
        self.mission_count, self.mission_items = None, {}
        for _ in range(3):
            self.m.mav.mission_request_list_send(self.ts, self.tc, mission_type=1)
            end = time.time() + 3
            while time.time() < end and self.mission_count is None:
                self.pump(0.1)
            if self.mission_count is not None:
                break
        if self.mission_count is None:
            return None
        for seq in range(self.mission_count):
            for _ in range(5):
                self.m.mav.mission_request_int_send(self.ts, self.tc, seq, mission_type=1)
                end = time.time() + 1.5
                while time.time() < end and seq not in self.mission_items:
                    self.pump(0.05)
                if seq in self.mission_items:
                    break
            if seq not in self.mission_items:
                return None
        self.m.mav.mission_ack_send(self.ts, self.tc, mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=1)
        return [self.mission_items[i] for i in range(self.mission_count)]

    def set_mode(self, mode, timeout=5):
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                     mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, wait=False)
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.2)
            if self.mode() == mode:
                return True
        return False

    def goto(self, lat, lon, alt):
        self.m.mav.set_position_target_global_int_send(
            int((time.time() - self.t0) * 1000) & 0xFFFFFFFF, self.ts, self.tc,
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
        return time.time() - self.last_hb < HEARTBEAT_TIMEOUT_S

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
    print(text)
    if V is None or V.ts is None:
        return
    msg = "MSN: " + text
    for i in range(0, len(msg), 50):           # STATUSTEXT max 50 chars per chunk
        try:
            V.m.mav.statustext_send(severity, msg[i:i + 50].encode("ascii", "replace"))
        except Exception:
            pass


def check(ok, text):
    sev = mavutil.mavlink.MAV_SEVERITY_INFO if ok else mavutil.mavlink.MAV_SEVERITY_ERROR
    log(f"[{'PASS' if ok else 'FAIL'}] {text}", sev)
    return ok


# ======================================================================
# Preflight
# ======================================================================
def fence_checks(wps, radius):
    """Validate that the geofence is enabled and encloses HOME, legs and RTL routes."""
    ok_all = True
    names = ["FENCE_ENABLE", "FENCE_TYPE", "FENCE_ALT_MAX", "FENCE_RADIUS", "FENCE_MARGIN", "FENCE_ACTION"]
    p = {}
    for n in names:
        try:
            v = V.get_param(n)
            p[n] = float(v) if v is not None else None
        except Exception as e:
            log(f"Could not read {n}: {e}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            p[n] = None

    # RTL parameters: older firmware uses centimetres (RTL_ALT, RTL_ALT_FINAL),
    # newer firmware may use metres (RTL_ALT_M, RTL_ALT_FINAL_M)
    rtl_alt_m, rtl_alt_name = V.get_param_any([("RTL_ALT", 0.01), ("RTL_ALT_M", 1.0)])
    rtl_fin_m, rtl_fin_name = V.get_param_any([("RTL_ALT_FINAL", 0.01), ("RTL_ALT_FINAL_M", 1.0)])

    log("Params: " + ", ".join(f"{n}={p[n]:g}" if p[n] is not None else f"{n}=?" for n in names))
    log(f"RTL: {rtl_alt_name or 'RTL_ALT?'} -> {rtl_alt_m if rtl_alt_m is not None else '?'} m, "
        f"{rtl_fin_name or 'RTL_ALT_FINAL?'} -> {rtl_fin_m if rtl_fin_m is not None else '?'} m")

    missing = [n for n in ("FENCE_ENABLE", "FENCE_TYPE") if p[n] is None]
    if rtl_alt_m is None:
        missing.append("RTL_ALT")
    if rtl_fin_m is None:
        missing.append("RTL_ALT_FINAL")
    if missing:
        rtl_like = sorted(k for k in V.params if k.startswith("RTL"))
        if rtl_like:
            log(f"RTL parameters on this vehicle: {rtl_like}")
        return check(False, f"Could not read parameters: {missing}")

    ok_all &= check(int(p["FENCE_ENABLE"]) == 1, f"Geofence enabled (FENCE_ENABLE={int(p['FENCE_ENABLE'])})")
    ftype = int(p["FENCE_TYPE"])
    present, enabled, healthy = V.sensor_flags(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE)
    log(f"Vehicle fence status: present={present}, enabled={enabled}, healthy={healthy}")
    ok_all &= check(healthy or not present, "Fence not currently breached")
    if p.get("FENCE_ACTION") is not None:
        ok_all &= check(int(p["FENCE_ACTION"]) != 0, f"Fence breach action set (FENCE_ACTION={int(p['FENCE_ACTION'])})")

    # Altitude fence must accommodate the mission and RTL
    if ftype & 1:
        amax = p.get("FENCE_ALT_MAX")
        if amax is None:
            ok_all &= check(False, "Could not read FENCE_ALT_MAX (altitude fence is enabled)")
        else:
            ok_all &= check(amax >= TAKEOFF_ALT_M + FENCE_ALT_MARGIN_M,
                            f"FENCE_ALT_MAX {amax:.0f} m >= mission {TAKEOFF_ALT_M:.0f} m + {FENCE_ALT_MARGIN_M:.0f} m")
            ok_all &= check(max(rtl_alt_m, TAKEOFF_ALT_M) <= amax - 5,
                            f"RTL altitude {max(rtl_alt_m, TAKEOFF_ALT_M):.0f} m stays below fence ceiling")
    ok_all &= check(abs(rtl_fin_m) < 0.01, f"RTL lands at HOME ({rtl_fin_name} = {rtl_fin_m:g} m)")

    # Horizontal fence: download polygon/circle items uploaded from Mission Planner
    items = V.download_fence()
    if items is None:
        return check(False, "Could not download fence from vehicle") and False
    incl_polys, excl_polys, incl_circles, excl_circles = [], [], [], []
    i = 0
    while i < len(items):
        it = items[i]
        if it.command in (5001, 5002):                    # polygon vertex (inclusion / exclusion)
            n = int(it.param1)
            verts = [(items[k].x / 1e7, items[k].y / 1e7) for k in range(i, min(i + n, len(items)))]
            (incl_polys if it.command == 5001 else excl_polys).append(verts)
            i += max(n, 1)
            continue
        if it.command in (5003, 5004):                    # circle (inclusion / exclusion)
            (incl_circles if it.command == 5003 else excl_circles).append((it.x / 1e7, it.y / 1e7, it.param1))
        i += 1

    log(f"Fence downloaded: {len(incl_polys)} inclusion polygon(s), {len(incl_circles)} inclusion circle(s)")
    with open("fence_downloaded.txt", "w") as f:
        f.write("# Fence downloaded from vehicle by mission.py\n")
        for k, poly in enumerate(incl_polys):
            f.write(f"# Inclusion polygon {k + 1}\n")
            for la, lo in poly:
                f.write(f"{la:.7f},{lo:.7f}\n")
        for la, lo, r in incl_circles:
            f.write(f"# Inclusion circle: {la:.7f},{lo:.7f} radius {r:.1f} m\n")

    has_horizontal = bool(incl_polys or incl_circles or (ftype & 2))
    ok_all &= check(has_horizontal, "Horizontal fence (polygon or circle) present")
    if ftype & 4:
        ok_all &= check(bool(incl_polys), "FENCE_TYPE includes polygon and a polygon is uploaded")

    # Points the vehicle may occupy: HOME, laps (A-B-C-D-A), takeoff leg, RTL from anywhere
    home = to_xy(HOME_LAT, HOME_LON)
    pts = [to_xy(la, lo) for _, la, lo in wps]
    path = sample_segment(home, pts[0])
    for k in range(4):
        path += sample_segment(pts[k], pts[(k + 1) % 4])
    rtl_routes = []
    for s in path[::3]:
        rtl_routes += sample_segment(s, home, step=5.0)
    all_pts = path + rtl_routes

    margin = p.get("FENCE_MARGIN") or 0
    need = max(FENCE_CLEARANCE_M, radius + margin)

    for poly_ll in incl_polys:
        poly = [to_xy(la, lo) for la, lo in poly_ll]
        inside = all(point_in_polygon(q, poly) for q in all_pts)
        ok_all &= check(inside, "HOME, all waypoints, legs and RTL routes inside fence polygon")
        if inside:
            clr = min(dist_to_polygon_edge(q, poly) for q in all_pts)
            ok_all &= check(clr >= need, f"Clearance to fence edge {clr:.1f} m (need >= {need:.1f} m)")
    for la, lo, r in incl_circles:
        c = to_xy(la, lo)
        worst = max(math.hypot(q[0] - c[0], q[1] - c[1]) for q in all_pts)
        ok_all &= check(worst <= r - need, f"Path within inclusion circle ({worst:.0f} m of {r:.0f} m)")
    if ftype & 2 and p.get("FENCE_RADIUS"):
        worst = max(math.hypot(q[0] - home[0], q[1] - home[1]) for q in all_pts)
        ok_all &= check(worst <= p["FENCE_RADIUS"] - need,
                        f"Path within FENCE_RADIUS ({worst:.0f} m of {p['FENCE_RADIUS']:.0f} m)")
    for poly_ll in excl_polys:
        poly = [to_xy(la, lo) for la, lo in poly_ll]
        ok_all &= check(not any(point_in_polygon(q, poly) for q in all_pts), "Path avoids exclusion polygon")
    return ok_all


def preflight(wps, laps, radius):
    log("===== PREFLIGHT CHECKS =====")
    ok_all = True

    # 1. Inputs
    for ok, text in validate_inputs(wps, laps, radius):
        ok_all &= check(ok, text)

    # 2. Connection + vehicle type
    ok_all &= check(V.link_ok(), f"Active MAVLink connection (sys {V.ts}, comp {V.tc})")
    ok_all &= check(V.hb.type == mavutil.mavlink.MAV_TYPE_QUADROTOR, f"Vehicle is a quadcopter (MAV_TYPE={V.hb.type})")
    ok_all &= check(not V.armed(), "Vehicle is disarmed")

    # 3. Wait for GPS, EKF and pre-arm checks to settle
    log(f"Waiting up to {PREARM_WAIT_S} s for GPS/EKF/pre-arm ...")
    end = time.time() + PREARM_WAIT_S
    PREARM_BIT = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
    EKF_NEED = 1 | 2 | 16 | 32      # attitude, horiz vel, horiz abs pos, vert abs pos
    while time.time() < end:
        V.pump(0.5)
        gps_ok = V.gps is not None and V.gps.fix_type >= 3 and V.gps.satellites_visible >= MIN_GPS_SATS
        ekf_ok = V.ekf is not None and (V.ekf.flags & EKF_NEED) == EKF_NEED and not (V.ekf.flags & 128)
        pres, _, health = V.sensor_flags(PREARM_BIT)
        prearm_ok = health if pres else True
        if gps_ok and ekf_ok and prearm_ok:
            break

    g = V.gps
    ok_all &= check(g is not None and g.fix_type >= 3 and g.satellites_visible >= MIN_GPS_SATS,
                    f"GPS 3D fix (fix={g.fix_type if g else 'none'}, sats={g.satellites_visible if g else 0})")
    e = V.ekf
    ok_all &= check(e is not None and (e.flags & EKF_NEED) == EKF_NEED and not (e.flags & 128),
                    "EKF position estimate healthy")
    pres, _, health = V.sensor_flags(PREARM_BIT)
    if not pres:
        log("Pre-arm status bit not reported by this firmware; arming ack will confirm")
    prearm_ok = health if pres else True
    ok_all &= check(prearm_ok, "No active pre-arm failures (vehicle ready to arm)")
    if not prearm_ok:
        for t in V.prearm_msgs[-5:]:
            log(f"   reason: {t}", mavutil.mavlink.MAV_SEVERITY_ERROR)

    # 4. HOME position
    h = V.request_home()
    if h is None:
        ok_all &= check(False, "HOME position received from vehicle")
    else:
        hlat, hlon = h.latitude / 1e7, h.longitude / 1e7
        d = dist_m(hlat, hlon, HOME_LAT, HOME_LON)
        ok_all &= check(d <= HOME_TOLERANCE_M,
                        f"SITL HOME {hlat:.6f},{hlon:.6f} is {d:.1f} m from required HOME")
        lat, lon = V.latlon()
        if lat is not None:
            d2 = dist_m(lat, lon, hlat, hlon)
            ok_all &= check(d2 <= HOME_TOLERANCE_M, f"Vehicle sitting at HOME ({d2:.1f} m away)")

    # 5. Battery
    b = V.battery()
    ok_all &= check(b < 0 or b >= MIN_BATTERY_PCT, f"Battery {b}% (need >= {MIN_BATTERY_PCT}%)")

    # 6. Geofence + RTL configuration
    ok_all &= fence_checks(wps, radius)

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
    b = V.battery()
    if 0 <= b < RTL_BATTERY_PCT:
        raise Abort(f"Battery low ({b}%)")


def arm_and_takeoff():
    if not V.set_mode(GUIDED):
        raise Abort("Could not switch to GUIDED")
    log("Mode GUIDED. Arming ...")
    res = V.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 0, timeout=5)  # p2=0: no force
    end = time.time() + 10
    while time.time() < end and not V.armed():
        V.pump(0.2)
    if not V.armed():
        raise Abort(f"Arming rejected by vehicle (ack={res})")
    log("Armed")

    res = V.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=TAKEOFF_ALT_M)
    if res not in (None, mavutil.mavlink.MAV_RESULT_ACCEPTED):
        raise Abort(f"Takeoff rejected (ack={res})")
    log(f"Taking off to {TAKEOFF_ALT_M:.0f} m")
    end, last = time.time() + 90, 0
    while True:
        V.pump(0.2)
        safety_monitor()
        alt = V.rel_alt() or 0
        if time.time() - last > 3:
            print(f"   altitude {alt:.1f} m")
            last = time.time()
        if alt >= TAKEOFF_ALT_M - 1.0:
            break
        if time.time() > end:
            raise Abort("Takeoff timeout")
    log(f"Reached {V.rel_alt():.1f} m")


def fly_to(name, lat, lon, radius):
    la0, lo0 = V.latlon()
    timeout = dist_m(la0, lo0, lat, lon) / 2.0 + 60       # generous: >= 2 m/s average
    V.goto(lat, lon, TAKEOFF_ALT_M)
    start = last_send = last_print = time.time()
    while True:
        V.pump(0.2)
        safety_monitor()
        la, lo = V.latlon()
        d = dist_m(la, lo, lat, lon)
        alt_err = abs((V.rel_alt() or 0) - TAKEOFF_ALT_M)
        if d <= radius and alt_err <= ALT_TOLERANCE_M:
            return d
        if time.time() - last_send > 2:                    # refresh target
            V.goto(lat, lon, TAKEOFF_ALT_M)
            last_send = time.time()
        if time.time() - last_print > 3:
            print(f"   -> {name}: {d:5.1f} m to go, alt {V.rel_alt():.1f} m")
            last_print = time.time()
        if time.time() - start > timeout:
            raise Abort(f"Timeout flying to {name}")


def rtl_and_land():
    if V.mode() != RTL:
        V.set_mode(RTL)
    log("RTL engaged - returning to HOME")
    end, last = time.time() + 300, 0
    while time.time() < end:
        V.pump(0.3)
        if not V.link_ok():
            log("Lost heartbeat during RTL", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
            return False
        if time.time() - last > 4:
            la, lo = V.latlon()
            print(f"   RTL: {dist_m(la, lo, HOME_LAT, HOME_LON):.1f} m from HOME, alt {V.rel_alt():.1f} m")
            last = time.time()
        landed = V.ext is not None and V.ext.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        if not V.armed() and (landed or (V.rel_alt() or 0) < 1.0):
            break
    la, lo = V.latlon()
    d = dist_m(la, lo, HOME_LAT, HOME_LON)
    ok1 = check(not V.armed(), "Vehicle disarmed")
    ok2 = check(d <= LAND_TOLERANCE_M, f"Landed at HOME ({d:.1f} m from HOME)")
    return ok1 and ok2


# ======================================================================
# Main
# ======================================================================
def main():
    global V
    ap = argparse.ArgumentParser(description="Autonomous quadcopter mission (ArduCopter SITL)")
    ap.add_argument("--connect", default=None,
                    help="force one connection string; default: try all known SITL ports")
    ap.add_argument("--waypoints", default=WAYPOINT_FILE)
    ap.add_argument("--laps", type=int, default=NUM_LAPS)
    ap.add_argument("--radius", type=float, default=ACCEPT_RADIUS_M)
    args = ap.parse_args()

    # Load the waypoint file before connecting (no flight without valid input)
    try:
        wps = load_waypoints(args.waypoints)
    except ValueError as e:
        print(f"[FAIL] Waypoint file: {e}\nMission aborted - vehicle NOT armed.")
        return 1

    if args.connect:
        candidates = [args.connect]
    else:
        candidates = [CONNECTION] + [c for c in CANDIDATE_CONNECTIONS if c != CONNECTION]

    V = None
    for c in candidates:
        print(f"Trying {c} ...")
        try:
            cand = Vehicle(c)
        except Exception as e:            # port closed, or already in use by another program
            print(f"   not available ({type(e).__name__}: {e})")
            continue
        if cand.wait_vehicle(timeout=4):
            V = cand
            print(f"   connected through {c}")
            break
        print("   port open, but no heartbeat from an ArduCopter")
        try:
            cand.m.close()
        except Exception:
            pass
    if V is None:
        print("[FAIL] No heartbeat on any port. Check that Mission Planner's simulator is running "
              "and that the MAVLink mirror (UDP 14551) is connected.")
        return 1
    V.request_streams()
    V.pump(2.0)
    log(f"Connected to ArduCopter (sys {V.ts}). Laps={args.laps}, radius={args.radius} m")
    for n, la, lo in wps:
        log(f"WP {n}: {la:.6f}, {lo:.6f}")

    try:
        passed = preflight(wps, args.laps, args.radius)
    except Exception as e:
        import traceback
        traceback.print_exc()
        log(f"[FAIL] Preflight error: {type(e).__name__}: {e}", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        passed = False
    if not passed:
        log("Preflight FAILED - arming blocked, mission aborted", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        V.pump(1.0)
        return 2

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
    except Abort as e:
        log(f"ABORT: {e}", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        if V.armed() and V.link_ok():
            if V.mode() in (GUIDED,):
                V.set_mode(RTL)
            ok = rtl_and_land() and False
        else:
            ok = False
    except KeyboardInterrupt:
        log("Interrupted by user - commanding RTL", mavutil.mavlink.MAV_SEVERITY_WARNING)
        if V.armed():
            V.set_mode(RTL)
        return 3

    log("MISSION COMPLETE" if ok else "MISSION ENDED WITH ERRORS",
        mavutil.mavlink.MAV_SEVERITY_NOTICE if ok else mavutil.mavlink.MAV_SEVERITY_ERROR)
    V.pump(1.0)
    return 0 if ok else 4


if __name__ == "__main__":
    sys.exit(main())