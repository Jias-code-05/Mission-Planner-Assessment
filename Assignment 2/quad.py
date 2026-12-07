#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
quad_mission.py  -  Autonomous quadcopter mission for ArduPilot SITL
                    (Mission Planner + ArduCopter), written with pymavlink.

What the script does
  1. Connects to the simulated vehicle and runs PREFLIGHT CHECKS
       connection, inputs (waypoint file / laps / radius), GPS, HOME,
       geofence (enabled + geometry + altitude), RTL settings, pre-arm status
  2. Arms ONLY if every check passes (it never forces/bypasses arming)
  3. Takes off to 35 m (relative to HOME)
  4. Flies A -> B -> C -> D for the configured number of laps (GUIDED mode)
  5. Switches to RTL, then verifies landing + disarm at HOME

Every message is printed in the terminal AND sent to Mission Planner
(MAVLink STATUSTEXT -> Messages tab).

Examples
  python quad_mission.py --check-only                  (checks only, no flight)
  python quad_mission.py --laps 1 --radius 5           (run 1)
  python quad_mission.py --laps 2 --radius 10          (run 2)
  python quad_mission.py --waypoints bad_waypoints.txt (must be BLOCKED)
"""
import os
os.environ.setdefault("MAVLINK20", "1")   # fence download needs MAVLink 2

import sys
import time
import math
import argparse
import textwrap
from datetime import datetime
from pymavlink import mavutil

mavlink = mavutil.mavlink

# =====================================================================
#                      USER CONFIGURATION (edit here)
# =====================================================================
CONNECTION_STRING = "tcp:127.0.0.1:5763"   # see guide: alternatives below
#   "tcp:127.0.0.1:5762"        another SITL TCP port
#   "udpin:0.0.0.0:14550"       Mission Planner MAVLink mirror (UDP)
WAYPOINT_FILE     = "waypoints.txt"        # editable input file
NUM_LAPS          = 1                    # positive integer
ACCEPT_RADIUS_M   = 5.0                    # waypoint acceptance radius (metres)
MISSION_ALT_M     = 35.0                   # altitude relative to HOME
GROUND_SPEED_MS   = 8.0                    # cruise speed between waypoints

HOME_LAT = 34.068635                       # COMPULSORY - do not change
HOME_LON = 72.641571                       # COMPULSORY - do not change

# ---- tolerances / limits ------------------------------------------------
HOME_TOLERANCE_M       = 5.0     # SITL home must be this close to the required HOME
FENCE_CLEARANCE_M      = 10.0    # waypoints/legs must stay this far inside the fence
FENCE_ALT_MARGIN_M     = 10.0    # fence max altitude must exceed mission alt by this
ALT_TOLERANCE_M        = 2.0     # altitude window for "reached"
MIN_GPS_FIX            = 3       # 3 = 3D fix
MIN_SATELLITES         = 6
MAX_HDOP_X100          = 250     # HDOP * 100  (2.5)
MAX_WP_DIST_FROM_HOME  = 500.0   # sanity limit for waypoints (m)
MIN_WP_SEPARATION_M    = 10.0    # the 4 waypoints must be distinct
RADIUS_MIN_M, RADIUS_MAX_M = 1.0, 50.0
MAX_LAPS               = 50
TAKEOFF_TIMEOUT_S      = 90
WP_TIMEOUT_S           = 180
RTL_TIMEOUT_S          = 300
PREARM_WAIT_S          = 45
LANDING_TOLERANCE_M    = 5.0     # landed within this distance of HOME
# Source (sysid, compid) used ONLY for STATUSTEXT so Mission Planner shows the
# text in its Messages tab. If messages do not appear, try --status-src 1,191
STATUS_SRC = (1, 1)
# =====================================================================

EARTH_R = 6371000.0
PREARM_HEALTH_BIT = 0x10000000   # MAV_SYS_STATUS_PREARM_CHECK
SEV_INFO, SEV_WARN, SEV_ERR = 6, 4, 3


class MissionAbort(Exception):
    pass


# ------------------------------ geometry --------------------------------
def ll_to_xy(lat, lon):
    """Lat/lon -> local metres (x east, y north) relative to HOME."""
    x = math.radians(lon - HOME_LON) * EARTH_R * math.cos(math.radians(HOME_LAT))
    y = math.radians(lat - HOME_LAT) * EARTH_R
    return (x, y)


def dist_m(lat1, lon1, lat2, lon2):
    """Great-circle (haversine) distance in metres."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


def point_in_poly(p, poly):
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside


def dist_point_segment(p, a, b):
    px, py = p
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def poly_margin(p, poly):
    """+distance to nearest edge if inside the polygon, -distance if outside."""
    d = min(dist_point_segment(p, poly[i], poly[(i + 1) % len(poly)])
            for i in range(len(poly)))
    return d if point_in_poly(p, poly) else -d


class Fence:
    """Inclusion regions downloaded from the vehicle (polygons + circles)."""

    def __init__(self, items):
        self.polys, self.circles, self.exclusions = [], [], 0
        cur, need = [], 0
        for it in items:
            c = it.command
            if c == 5001:                        # inclusion polygon vertex
                if not cur:
                    need = int(it.param1)
                cur.append(ll_to_xy(it.x / 1e7, it.y / 1e7))
                if len(cur) == need:
                    self.polys.append(cur)
                    cur = []
            elif c == 5003:                      # inclusion circle
                cx, cy = ll_to_xy(it.x / 1e7, it.y / 1e7)
                self.circles.append((cx, cy, it.param1))
            elif c in (5002, 5004):              # exclusion zones
                self.exclusions += 1

    def valid(self):
        return any(len(p) >= 3 for p in self.polys)

    def margin(self, p):
        """Best (largest) clearance in metres to the boundary; negative = outside."""
        vals = [poly_margin(p, poly) for poly in self.polys if len(poly) >= 3]
        vals += [r - math.hypot(p[0] - cx, p[1] - cy) for cx, cy, r in self.circles]
        return max(vals) if vals else None


def leg_min_margin(fence, a, b, step=2.0):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    worst = None
    for i in range(n + 1):
        t = i / n
        m = fence.margin((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        worst = m if worst is None else min(worst, m)
    return worst


# ------------------------------ file loader -----------------------------
def load_waypoints(path):
    """Return (waypoints, errors). waypoint = dict(name, lat, lon, xy)."""
    wps, errors = [], []
    try:
        with open(path, "r", encoding="utf-8") as f:
            lines = f.readlines()
    except OSError as e:
        return [], [f"cannot open '{path}': {e.strerror}"]
    for no, raw in enumerate(lines, 1):
        line = raw.split("#")[0].strip()
        if not line or line.lower().startswith("name"):
            continue
        parts = [p.strip() for p in line.split(",")]
        if len(parts) != 3:
            errors.append(f"line {no}: expected 'name,lat,lon'")
            continue
        try:
            lat, lon = float(parts[1]), float(parts[2])
        except ValueError:
            errors.append(f"line {no}: lat/lon are not numbers")
            continue
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            errors.append(f"line {no}: lat/lon out of range")
            continue
        wps.append({"name": parts[0], "lat": lat, "lon": lon, "xy": ll_to_xy(lat, lon)})
    if not errors and len(wps) != 4:
        errors.append(f"need exactly 4 waypoints, found {len(wps)}")
    return wps, errors


# ------------------------------ main class ------------------------------
class Mission:
    def __init__(self, args):
        self.args = args
        self.m = None
        self.sysid = None
        self.compid = None
        self.armed = False
        self.mode = "UNKNOWN"
        self.acks = {}
        self.params = {}
        self.prearm_msgs = []          # (time, text)
        self.results = []              # (name, ok, detail)
        self.waypoints = []
        self.laps = None
        self.radius = None
        self.fence = None
        self.alt_fence_max = None
        self.last_pos_time = 0

    # ---------------- logging (terminal + Mission Planner) ----------------
    def send_statustext(self, sev, text):
        if self.m is None:
            return
        mav = self.m.mav
        old = (mav.srcSystem, mav.srcComponent)
        mav.srcSystem, mav.srcComponent = self.args.status_src
        try:
            for chunk in textwrap.wrap(text, 48) or [""]:
                mav.statustext_send(sev, chunk.encode("utf-8")[:50])
        except Exception:
            pass
        finally:
            mav.srcSystem, mav.srcComponent = old

    def log(self, text, sev=SEV_INFO):
        print(f"[{datetime.now().strftime('%H:%M:%S')}] {text}", flush=True)
        self.send_statustext(sev, text)

    def check(self, name, ok, detail=""):
        self.results.append((name, ok, detail))
        tag = "PASS" if ok else "FAIL"
        self.log(f"[{tag}] {name}" + (f": {detail}" if detail else ""),
                 SEV_INFO if ok else SEV_ERR)
        return ok

    # ---------------- low-level MAVLink helpers ----------------
    def _handle(self, msg):
        t = msg.get_type()
        if t == "BAD_DATA":
            return
        if t == "HEARTBEAT":
            if (msg.autopilot == mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                    and msg.type == mavlink.MAV_TYPE_QUADROTOR):
                if self.sysid is None:
                    self.sysid, self.compid = msg.get_srcSystem(), msg.get_srcComponent()
                if msg.get_srcSystem() == self.sysid:
                    self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.mode = mavutil.mode_string_v10(msg)
        elif t == "STATUSTEXT":
            text = str(msg.text).rstrip("\x00")
            print(f"      [vehicle] {text}", flush=True)
            if text.startswith("PreArm"):
                self.prearm_msgs.append((time.time(), text))
        elif t == "COMMAND_ACK":
            self.acks[msg.command] = msg.result
        elif t == "PARAM_VALUE":
            self.params[str(msg.param_id).rstrip("\x00")] = msg.param_value
        elif t == "GLOBAL_POSITION_INT":
            self.last_pos_time = time.time()

    def wait_msg(self, mtype, timeout=5.0, cond=None):
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(blocking=True, timeout=max(0.01, min(0.5, end - time.time())))
            if msg is None:
                continue
            self._handle(msg)
            if msg.get_type() == mtype and (cond is None or cond(msg)):
                return msg
        return None

    def pump(self, seconds=0.2):
        end = time.time() + seconds
        while time.time() < end:
            msg = self.m.recv_match(blocking=True, timeout=max(0.01, end - time.time()))
            if msg is not None:
                self._handle(msg)

    def msg(self, name):
        return self.m.messages.get(name)

    def send_command(self, cmd, params, timeout=5.0):
        self.acks.pop(cmd, None)
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.sysid, self.compid, cmd, 0, *p)
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.1)
            if cmd in self.acks:
                return self.acks[cmd]
        return None

    def get_param(self, name, timeout=4.0):
        self.params.pop(name, None)
        self.m.mav.param_request_read_send(self.sysid, self.compid, name.encode("ascii"), -1)
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.1)
            if name in self.params:
                return self.params[name]
        return None

    def position(self):
        """(lat, lon, altitude above HOME in m) from the latest GLOBAL_POSITION_INT."""
        g = self.msg("GLOBAL_POSITION_INT")
        if g is None:
            return None
        return (g.lat / 1e7, g.lon / 1e7, g.relative_alt / 1000.0)

    def set_mode(self, name, timeout=6.0):
        mode_id = self.m.mode_mapping()[name]
        end = time.time() + timeout
        while time.time() < end:
            self.m.mav.set_mode_send(self.sysid, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
            self.pump(0.6)
            if self.mode == name:
                return True
        return False

    # ---------------- 1. connection ----------------
    def connect(self):
        self.log(f"Connecting to {self.args.connect} ...")
        try:
            self.m = mavutil.mavlink_connection(self.args.connect, source_system=255,
                                                source_component=190)
        except Exception as e:
            print(f"[FAIL] Cannot open connection: {e}")
            return False
        hb = None
        end = time.time() + 15
        while time.time() < end and self.sysid is None:
            self.pump(0.5)
        if self.sysid is None:
            self.check("Vehicle connection", False, "no ArduCopter heartbeat in 15 s")
            return False
        self.m.target_system, self.m.target_component = self.sysid, self.compid
        self.m.mav.request_data_stream_send(self.sysid, self.compid,
                                            mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        self.pump(1.0)
        self.check("Vehicle connection", True,
                    f"ArduCopter sysid {self.sysid}, mode {self.mode}")
        return True

    # ---------------- 2. inputs ----------------
    def check_inputs(self):
        # laps
        try:
            laps = int(str(self.args.laps))
            ok = 1 <= laps <= MAX_LAPS
            self.laps = laps if ok else None
            self.check("Lap count", ok, f"{laps} lap(s)" if ok
                       else f"{laps} invalid - need integer 1..{MAX_LAPS}")
        except ValueError:
            self.check("Lap count", False, f"'{self.args.laps}' is not a positive integer")
        # radius
        try:
            r = float(str(self.args.radius))
            ok = RADIUS_MIN_M <= r <= RADIUS_MAX_M
            self.radius = r if ok else None
            self.check("Acceptance radius", ok, f"{r} m" if ok
                       else f"{r} m invalid - need {RADIUS_MIN_M}..{RADIUS_MAX_M} m")
        except ValueError:
            self.check("Acceptance radius", False, f"'{self.args.radius}' is not a number")
        # waypoint file
        wps, errors = load_waypoints(self.args.waypoints)
        if not errors:
            for w in wps:
                d = dist_m(HOME_LAT, HOME_LON, w["lat"], w["lon"])
                if d > MAX_WP_DIST_FROM_HOME:
                    errors.append(f"WP {w['name']} is {d:.0f} m from HOME (max {MAX_WP_DIST_FROM_HOME:.0f})")
            for i in range(4) if len(wps) == 4 else []:
                for j in range(i + 1, 4):
                    d = math.hypot(wps[i]["xy"][0] - wps[j]["xy"][0], wps[i]["xy"][1] - wps[j]["xy"][1])
                    if d < MIN_WP_SEPARATION_M:
                        errors.append(f"WP {wps[i]['name']} and {wps[j]['name']} only {d:.1f} m apart")
            if not errors and self.radius is not None:
                legs = [math.hypot(wps[i]["xy"][0] - wps[(i + 1) % 4]["xy"][0],
                                   wps[i]["xy"][1] - wps[(i + 1) % 4]["xy"][1]) for i in range(4)]
                if self.radius >= min(legs) / 2:
                    errors.append(f"radius {self.radius} m too big for shortest leg {min(legs):.1f} m")
        if errors:
            self.check("Waypoint file", False, "; ".join(errors))
        else:
            self.waypoints = wps
            self.check("Waypoint file", True, f"{len(wps)} waypoints: " +
                       ", ".join(w["name"] for w in wps))

    # ---------------- 3. GPS ----------------
    def check_gps(self):
        end = time.time() + PREARM_WAIT_S
        ok, detail = False, "no GPS data"
        while time.time() < end:
            self.pump(0.5)
            g = self.msg("GPS_RAW_INT")
            if g is not None:
                detail = f"fix={g.fix_type}, sats={g.satellites_visible}, HDOP={g.eph / 100:.2f}"
                ok = (g.fix_type >= MIN_GPS_FIX and g.satellites_visible >= MIN_SATELLITES
                      and g.eph <= MAX_HDOP_X100)
                if ok:
                    break
        self.check("GPS / position", ok, detail)

    # ---------------- 4. HOME ----------------
    def check_home(self):
        if self.args.set_home:
            p = self.position()
            alt = (self.msg("GLOBAL_POSITION_INT").alt / 1000.0) if p else 0
            self.m.mav.command_int_send(self.sysid, self.compid, mavlink.MAV_FRAME_GLOBAL,
                                        mavlink.MAV_CMD_DO_SET_HOME, 0, 0, 0, 0, 0, 0,
                                        int(HOME_LAT * 1e7), int(HOME_LON * 1e7), alt)
            self.log("Requested HOME reset to the compulsory coordinates")
            self.pump(1.5)
        home = None
        end = time.time() + 20
        while time.time() < end and home is None:
            self.m.mav.command_long_send(self.sysid, self.compid, mavlink.MAV_CMD_REQUEST_MESSAGE,
                                         0, mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
            home = self.wait_msg("HOME_POSITION", 3)
        if home is None:
            self.check("HOME position", False, "vehicle has no valid HOME yet")
            return
        lat, lon = home.latitude / 1e7, home.longitude / 1e7
        err = dist_m(HOME_LAT, HOME_LON, lat, lon)
        self.check("HOME position", err <= HOME_TOLERANCE_M,
                   f"SITL HOME {lat:.6f},{lon:.6f} - {err:.1f} m from required"
                   + ("" if err <= HOME_TOLERANCE_M else " (restart SITL at correct HOME or use --set-home)"))

    # ---------------- 5. geofence ----------------
    def download_fence(self):
        F = mavlink.MAV_MISSION_TYPE_FENCE
        self.m.mav.mission_request_list_send(self.sysid, self.compid, F)
        cnt = self.wait_msg("MISSION_COUNT", 5, lambda x: x.mission_type == F)
        if cnt is None:
            return None
        items = []
        for seq in range(cnt.count):
            got = None
            for _ in range(3):
                self.m.mav.mission_request_int_send(self.sysid, self.compid, seq, F)
                got = self.wait_msg("MISSION_ITEM_INT", 3,
                                    lambda x, s=seq: x.seq == s and x.mission_type == F)
                if got:
                    break
            if got is None:
                return None
            items.append(got)
        self.m.mav.mission_ack_send(self.sysid, self.compid, mavlink.MAV_MISSION_ACCEPTED, F)
        return items

    def check_fence(self):
        enable = self.get_param("FENCE_ENABLE")
        ftype = self.get_param("FENCE_TYPE")
        action = self.get_param("FENCE_ACTION")
        amax = self.get_param("FENCE_ALT_MAX")
        if None in (enable, ftype, action, amax):
            self.check("Geofence parameters", False, "could not read FENCE_* parameters")
            return
        ftype = int(ftype)
        self.alt_fence_max = amax if ftype & 1 else None
        self.check("Geofence enabled", enable == 1, f"FENCE_ENABLE={int(enable)}")
        self.check("Geofence polygon type active", bool(ftype & 4), f"FENCE_TYPE={ftype} (needs bit 4)")
        self.check("Geofence breach action", int(action) != 0, f"FENCE_ACTION={int(action)}")
        need = MISSION_ALT_M + FENCE_ALT_MARGIN_M
        if ftype & 1:
            self.check("Fence altitude limit", amax >= need,
                       f"FENCE_ALT_MAX={amax:.0f} m, need >= {need:.0f} m")
        else:
            self.check("Fence altitude limit", True, "altitude fence not used")
        # polygon on the vehicle
        items = self.download_fence()
        if items is None:
            self.check("Geofence uploaded", False, "could not download fence from vehicle")
            return
        self.fence = Fence(items)
        self.check("Geofence uploaded", self.fence.valid(),
                   f"{len(self.fence.polys)} polygon(s), {len(self.fence.circles)} circle(s)"
                   if self.fence.valid() else "no valid inclusion polygon on the vehicle")
        if not self.fence.valid():
            return
        if self.fence.exclusions:
            self.log("WARNING: exclusion zones are not checked by this script", SEV_WARN)
        # geometry: HOME + all waypoints + all legs + RTL route
        if len(self.waypoints) != 4:
            self.check("Fence encloses HOME & path", False, "waypoints invalid - cannot test")
            return
        pts = [("HOME", (0.0, 0.0))] + [(w["name"], w["xy"]) for w in self.waypoints]
        problems = []
        for name, xy in pts:
            mg = self.fence.margin(xy)
            if mg is None or mg < FENCE_CLEARANCE_M:
                problems.append(f"{name} clearance {mg:.1f} m" if mg is not None else f"{name} outside")
        legs = [(pts[0], pts[1])] + [(pts[i], pts[i + 1]) for i in range(1, 4)]
        if (self.laps or 1) > 1:
            legs.append((pts[4], pts[1]))
        legs.append((pts[4], pts[0]))                     # RTL route D -> HOME
        for (n1, p1), (n2, p2) in legs:
            mg = leg_min_margin(self.fence, p1, p2)
            if mg is None or mg < FENCE_CLEARANCE_M:
                problems.append(f"leg {n1}->{n2} clearance {mg:.1f} m")
        self.check("Fence encloses HOME, waypoints, legs & RTL route", not problems,
                   f"all >= {FENCE_CLEARANCE_M:.0f} m inside" if not problems else "; ".join(problems))

    # ---------------- 6. RTL settings ----------------
    def get_param_any(self, names):
        """Try several parameter names (newer ArduPilot renamed some to *_M, in metres).
        Returns (value_in_cm_equivalent, name_used) or (None, None)."""
        for n in names:
            v = self.get_param(n, timeout=2.5)
            if v is not None:
                return (v * 100.0 if n.endswith("_M") else v), n
        return None, None

    def check_rtl(self):
        rtl_alt, n1 = self.get_param_any(["RTL_ALT", "RTL_ALT_M"])
        rtl_final, n2 = self.get_param_any(["RTL_ALT_FINAL", "RTL_ALT_FINAL_M"])
        if rtl_alt is None or rtl_final is None:
            self.check("RTL settings", False,
                       "could not read RTL parameters (tried RTL_ALT[_M], RTL_ALT_FINAL[_M])")
            return
        problems = []
        if abs(rtl_final) > 0.5:
            problems.append(f"{n2}={rtl_final / 100:.1f} m (must be 0 so it lands)")
        if self.alt_fence_max is not None and rtl_alt / 100.0 > self.alt_fence_max - 2:
            problems.append(f"{n1} {rtl_alt / 100:.0f} m too close to fence max {self.alt_fence_max:.0f} m")
        self.check("RTL settings", not problems,
                   f"{n1}={rtl_alt / 100:.0f} m, {n2}={rtl_final / 100:.0f} m (land at HOME)"
                   if not problems else "; ".join(problems))

    # ---------------- 7. pre-arm ----------------
    def check_prearm(self):
        self.check("Vehicle disarmed at start", not self.armed, "armed" if self.armed else "disarmed")
        start = time.time()
        ok = False
        end = start + PREARM_WAIT_S
        while time.time() < end:
            self.send_command(mavlink.MAV_CMD_RUN_PREARM_CHECKS, [], timeout=2)
            self.pump(1.0)
            s = self.msg("SYS_STATUS")
            if s is not None and (s.onboard_control_sensors_health & PREARM_HEALTH_BIT):
                ok = True
                break
        if ok:
            self.check("Vehicle pre-arm checks", True, "autopilot reports ready to arm")
        else:
            fails = []
            for t, txt in self.prearm_msgs:
                if t >= start and txt not in fails:
                    fails.append(txt)
            self.check("Vehicle pre-arm checks", False, "; ".join(fails[-3:]) or "autopilot not ready to arm")

    def preflight(self):
        self.log("===== PREFLIGHT CHECKS =====")
        self.check_inputs()
        self.check_gps()
        self.check_home()
        self.check_fence()
        self.check_rtl()
        self.check_prearm()
        failed = [r for r in self.results if not r[1]]
        if failed:
            self.log(f"PREFLIGHT FAILED ({len(failed)} check(s)) - ARMING BLOCKED", SEV_ERR)
            return False
        self.log("ALL PREFLIGHT CHECKS PASSED", SEV_INFO)
        return True

    # ---------------- flight ----------------
    def guard(self, expected_mode):
        if not self.armed:
            raise MissionAbort("vehicle disarmed unexpectedly")
        if self.mode != expected_mode:
            raise MissionAbort(f"mode changed to {self.mode} (expected {expected_mode}) - fence/failsafe?")

    def arm_and_takeoff(self):
        if not self.set_mode("GUIDED"):
            raise MissionAbort("could not enter GUIDED mode")
        self.log("Arming motors ...")
        self.send_command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1])
        end = time.time() + 12
        while time.time() < end and not self.armed:
            self.pump(0.3)
        if not self.armed:
            self.log("Arming refused by vehicle - mission cancelled", SEV_ERR)
            raise SystemExit(1)
        self.log("ARMED")
        self.log(f"Takeoff to {MISSION_ALT_M:.0f} m")
        self.send_command(mavlink.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, MISSION_ALT_M])
        t0, last = time.time(), 0
        while True:
            self.pump(0.3)
            self.guard("GUIDED")
            p = self.position()
            alt = p[2] if p else 0
            if time.time() - last > 4:
                self.log(f"Climbing: {alt:.1f} m"); last = time.time()
            if alt >= MISSION_ALT_M - ALT_TOLERANCE_M:
                self.log(f"Takeoff complete at {alt:.1f} m")
                break
            if time.time() - t0 > TAKEOFF_TIMEOUT_S:
                raise MissionAbort("takeoff timeout")
        self.send_command(mavlink.MAV_CMD_DO_CHANGE_SPEED, [1, self.args.speed, -1])

    def send_target(self, wp):
        self.m.mav.set_position_target_global_int_send(
            0, self.sysid, self.compid, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0x0DF8,                                  # position only
            int(wp["lat"] * 1e7), int(wp["lon"] * 1e7), MISSION_ALT_M,
            0, 0, 0, 0, 0, 0, 0, 0)

    def fly_to(self, wp, lap):
        self.log(f"Lap {lap}/{self.laps}: heading to WP {wp['name']}")
        t0 = time.time()
        last_send, last_print = 0, 0
        while True:
            now = time.time()
            if now - last_send >= 1.0:
                self.send_target(wp); last_send = now
            self.pump(0.2)
            self.guard("GUIDED")
            p = self.position()
            if p is None:
                continue
            d = dist_m(p[0], p[1], wp["lat"], wp["lon"])
            if now - last_print >= 5:
                self.log(f"WP {wp['name']}: {d:.0f} m to go, alt {p[2]:.0f} m")
                last_print = now
            if d <= self.radius and abs(p[2] - MISSION_ALT_M) <= ALT_TOLERANCE_M:
                self.log(f"WP {wp['name']} reached (within {d:.1f} m, radius {self.radius} m)")
                return
            if now - t0 > WP_TIMEOUT_S:
                raise MissionAbort(f"timeout reaching WP {wp['name']}")

    def fly_laps(self):
        for lap in range(1, self.laps + 1):
            for wp in self.waypoints:
                self.fly_to(wp, lap)
            self.log(f"LAP {lap}/{self.laps} COMPLETE")

    def monitor_until_disarmed(self, timeout):
        t0, last = time.time(), 0
        last_pos = self.position()
        while self.armed:
            self.pump(0.3)
            p = self.position()
            if p:
                last_pos = p
            if time.time() - last > 5 and p:
                d = dist_m(p[0], p[1], HOME_LAT, HOME_LON)
                self.log(f"{self.mode}: {d:.0f} m from HOME, alt {p[2]:.1f} m")
                last = time.time()
            if time.time() - t0 > timeout:
                self.log("Timeout waiting for landing/disarm", SEV_ERR)
                return False, last_pos
        self.pump(1.0)
        return True, self.position() or last_pos

    def rtl_and_verify(self):
        self.log("Final lap done - starting RTL")
        if not self.set_mode("RTL"):
            raise MissionAbort("could not enter RTL")
        ok, pos = self.monitor_until_disarmed(RTL_TIMEOUT_S)
        if not ok:
            raise MissionAbort("vehicle did not disarm after RTL")
        d = dist_m(pos[0], pos[1], HOME_LAT, HOME_LON)
        self.log("Vehicle DISARMED")
        landed = abs(pos[2]) <= 1.0
        at_home = d <= LANDING_TOLERANCE_M
        self.log(f"[{'PASS' if landed else 'FAIL'}] Landed (alt {pos[2]:.1f} m)",
                 SEV_INFO if landed else SEV_ERR)
        self.log(f"[{'PASS' if at_home else 'FAIL'}] At HOME ({d:.1f} m away)",
                 SEV_INFO if at_home else SEV_ERR)
        self.log("MISSION COMPLETE" if landed and at_home else "MISSION ENDED WITH PROBLEMS",
                 SEV_INFO if landed and at_home else SEV_ERR)

    def emergency_rtl(self, why):
        self.log(f"ABORT: {why}", SEV_ERR)
        if self.armed and self.mode not in ("RTL", "LAND"):
            self.log("Commanding RTL", SEV_WARN)
            self.set_mode("RTL")
        if self.armed:
            self.monitor_until_disarmed(RTL_TIMEOUT_S)
            self.log("Vehicle disarmed after abort", SEV_WARN)

    def run(self):
        if not self.connect():
            return 1
        if not self.preflight():
            return 2
        if self.args.check_only:
            self.log("--check-only: not arming")
            return 0
        try:
            self.arm_and_takeoff()
            self.fly_laps()
            self.rtl_and_verify()
        except MissionAbort as e:
            self.emergency_rtl(str(e))
            return 3
        except KeyboardInterrupt:
            self.emergency_rtl("Ctrl+C pressed")
            return 4
        return 0


def parse_args():
    ap = argparse.ArgumentParser(description="Autonomous quadcopter mission (ArduPilot SITL)")
    ap.add_argument("--connect", default=CONNECTION_STRING, help="MAVLink connection string")
    ap.add_argument("--waypoints", default=WAYPOINT_FILE, help="waypoint file (name,lat,lon)")
    ap.add_argument("--laps", default=NUM_LAPS, help="number of laps (positive integer)")
    ap.add_argument("--radius", default=ACCEPT_RADIUS_M, help="acceptance radius in metres")
    ap.add_argument("--speed", type=float, default=GROUND_SPEED_MS, help="cruise speed m/s")
    ap.add_argument("--check-only", action="store_true", help="run preflight checks and stop")
    ap.add_argument("--set-home", action="store_true",
                    help="send DO_SET_HOME with the compulsory coordinates before checking")
    ap.add_argument("--status-src", default=f"{STATUS_SRC[0]},{STATUS_SRC[1]}",
                    help="sysid,compid used for STATUSTEXT (default 1,1)")
    a = ap.parse_args()
    try:
        s, c = a.status_src.split(",")
        a.status_src = (int(s), int(c))
    except ValueError:
        ap.error("--status-src must look like 1,1")
    return a


if __name__ == "__main__":
    sys.exit(Mission(parse_args()).run())