from pymavlink import mavutil
import time 
import math

connection_string='tcp:127.0.0.1:5762'
wp_file=r'C:\Users\Dell\Documents\team swift\automation\assignment2\mission_waypoints.csv'
laps=-1 #lets see what happens if laps are negative...
radius=3
alt=35
home_lat=34.068635
home_long=72.641571

print("Connectinggg....")
master = mavutil.mavlink_connection(connection_string, source_system=1)

def send_text(text):
    print(text)
    master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, text[:50].encode())

master.wait_heartbeat()
send_text("HEARTBEATTTTT")

master.mav.request_data_stream_send(master.target_system, master.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

def set_mode(modename):
    mode_id=master.mode_mapping()[modename]

    if mode_id is None:
        send_text(f"Mode {modename} not recognized.")
        return
    send_text(f"Changing mode to: {modename} ID: {mode_id}")

    master.set_mode(mode_id)

    while True:
        msg=master.recv_match(type='HEARTBEAT', blocking=True)
        if msg.custom_mode == mode_id:
            send_text(f"Mode {modename} changed successfully")
            break

def arm():
    master.arducopter_arm()
    send_text("ARMINGGG")
    start=time.time()

    while True:
        msg=master.recv_match(type='HEARTBEAT', blocking=True)
        if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            send_text("Drone armed")
            break
        if time.time()-start>15:
            send_text("Failed to arm")
            raise SystemExit

def takeoff(altitude):
    send_text(f"Taking off to {altitude} m!!!!")
    master.mav.command_long_send(master.target_system, master.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,0,altitude)

    while True:
        msg=master.recv_match(type='GLOBAL_POSITION_INT', blocking =True)
        #print(msg.relative_alt/1000," m")
        if msg.relative_alt/1000 >= (altitude-1):
            send_text("reached target altitude!!!!")
            break

def landing():
    send_text("Starting RtL")
    set_mode("RTL")

    while True:
        pos=master.recv_match(type="GLOBAL_POSITION_INT",blocking=True)
        if pos.relative_alt/1000 <0.5:
            break
    while True:
        msg=master.recv_match(type='HEARTBEAT', blocking=True)
        if msg.get_srcSystem()==master.target_system:
            if not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                send_text("LANDEDDDDD and disarmed")
                break

def read_waypoints(filename):
    waypoints = []
    f = open(filename)
    lines = f.readlines()      
    f.close()

    for line in lines[1:]:     
        if line.strip() == "":     
            continue
        parts = line.strip().split(",")   
        name = parts[0]
        lat = float(parts[1])
        lon = float(parts[2])
        waypoints.append((name, lat, lon))

    return waypoints

def distance(lat1, lon1, lat2, lon2):
    dy=(lat2-lat1)*111320
    dx=(lon2-lon1)*111320 *math.cos(math.radians(lat1))
    return math.sqrt(dx*dx+dy*dy)

def preflight_checklist(waypoints):
    send_text("---Preflight checks---")
    flag=True

    if len(waypoints)==4:
        send_text("PASSED: 4 waypoints confirmed")
    else:
        send_text("FAILED: 4 waypoints not provided")
        flag=False


    if laps > 0:
        send_text("PASSED: laps perfect")
    else:
        send_text("FAILED: laps cant be below 0")
        flag=False


    if radius>0:
        send_text("PASSED: radius perfect")
    else:
        send_text("FAILED: radius cant be below 0")
        flag=False

    master.mav.command_long_send(master.target_system, master.target_component, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,242, 0, 0, 0, 0, 0, 0)
    home = master.recv_match(type='HOME_POSITION', blocking=True, timeout=5)
    if home is not None and distance(home.latitude / 1e7, home.longitude / 1e7, home_lat, home_long)<5:
        send_text("PASSED: home is giki!!")
    else:
        send_text("FAILED: home is wrong")
        flag=False

    return flag

def go_to_waypoiny(name, lat, long, alt, radius):
    send_text(f"Going to waypoint {name}")

    while True:
        master.mav.set_position_target_global_int_send(0,master.target_system,master.target_component, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b110111111000, int(lat*1e7), int(long*1e7),alt,0,0,0,0,0,0,0,0)

        msg=master.recv_match(type='GLOBAL_POSITION_INT',blocking=True)
        
        if distance(msg.lat/1e7, msg.lon/1e7,lat,long)<=radius:
            send_text(f"Reached waypoint {name}")
            break    

try:
    waypoints=read_waypoints(wp_file)

    if preflight_checklist(waypoints)==True:
        send_text("Preflight checklist passed!!")
        set_mode("GUIDED")
        arm()
        takeoff(alt)

        for lap in range(1, laps+1):
            for name,lat,long in waypoints:
                go_to_waypoiny(name,lat,long,alt,radius)
            send_text(f"Lap {lap} of {laps} completed !!")
        landing()
        send_text("MISSION COMPLETEEE!!!!")

    else:
        send_text("Preflight checklist FAILED not arming")
finally:
    master.close()

