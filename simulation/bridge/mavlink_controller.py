import socket, time
from pymavlink import mavutil

UDP_PORT    = 3333
MAX_SPEED   = 6.0     # m/s at full tilt
DEADZONE    = 15.0    # must match the ESP32
MAX_TILT    = 75.0    # must match the ESP32
TIMEOUT     = 0.5     # no data for this long -> stop the drone
FWD_SIGN    = 1       # flip if forward/back is reversed
RIGHT_SIGN  = 1       # flip if left/right is reversed
TAKEOFF_ALT = 15.0    # metres (the tallest building is 35 m)
CONNECT     = 'tcp:127.0.0.1:5762'

master = mavutil.mavlink_connection(CONNECT)
master.wait_heartbeat()
print("Connected to SITL, system", master.target_system)
# ask the drone to stream its position so we know its height
master.mav.request_data_stream_send(master.target_system, master.target_component,
                                    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
sock.settimeout(0.05)

alt = 0.0
vz_now = 0.0
def pump():
    """read everything the drone sent; keep the height and vertical speed up to date"""
    global alt, vz_now
    while True:
        msg = master.recv_match(blocking=False)
        if msg is None:
            break
        if msg.get_type() == 'GLOBAL_POSITION_INT':
            alt = msg.relative_alt / 1000.0
            vz_now = msg.vz / 100.0       # positive = going down

def scale(a):
    if abs(a) <= DEADZONE:
        return 0.0
    mag = (min(abs(a), MAX_TILT) - DEADZONE) / (MAX_TILT - DEADZONE)
    return mag * MAX_SPEED * (1 if a > 0 else -1)

def send_vel(vx, vy):
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000011111000111,   # velocity + yaw rate (yaw rate 0 = hold heading)
        0, 0, 0, vx, vy, 0, 0, 0, 0, 0, 0)

def wait_for(cond, seconds):
    t0 = time.time()
    while time.time() - t0 < seconds:
        pump()
        if cond():
            return True
        time.sleep(0.1)
    return cond()

def start_takeoff():
    print(">>> BUTTON: taking off")
    master.set_mode('GUIDED')
    wait_for(lambda: master.flightmode == 'GUIDED', 3)
    master.arducopter_arm()
    if not wait_for(lambda: master.motors_armed(), 10):
        print(">>> Arming failed. Wait for GPS/EKF (about a minute after SITL starts), then press again.")
        return False
    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                                 0, 0, 0, 0, 0, 0, TAKEOFF_ALT)
    return True

def start_landing():
    print(">>> BUTTON: landing")
    master.set_mode('LAND')

state = 'GROUND'          # GROUND -> TAKEOFF -> FLYING -> LANDING -> GROUND
takeoff_time = 0.0
start_alt = 0.0
still_since = None
land_still = None
saw_descent = False
land_start = 0.0
last_count = None
pitch = roll = 0.0
vx = vy = 0.0
last_rx = last_status = time.time()

print("Waiting for ESP32 data...  (press the takeoff button on the glove)")
while True:
    pump()

    try:
        data, _ = sock.recvfrom(1024)
        parts = data.decode().split(",")
        pitch, roll = float(parts[0]), float(parts[1])
        last_rx = time.time()
        if len(parts) > 2:
            count = int(parts[2])
            if last_count is not None and count != last_count:      # button was pressed
                if state == 'GROUND':
                    if start_takeoff():
                        state = 'TAKEOFF'
                        takeoff_time = time.time()
                        start_alt = alt
                        still_since = None
                elif state in ('TAKEOFF', 'FLYING'):
                    start_landing()
                    state = 'LANDING'
                    land_still = None
                    saw_descent = False
                    land_start = time.time()
            last_count = count
    except socket.timeout:
        pass
    except (ValueError, IndexError):
        continue

    if time.time() - last_rx > TIMEOUT:
        pitch = roll = 0.0

    armed = bool(master.motors_armed())
    if state == 'TAKEOFF':
        if not armed:
            print(">>> Disarmed during takeoff.")
            state = 'GROUND'
        else:
            climbed = alt - start_alt          # works from the ground and from a roof
            if abs(vz_now) < 0.3 and climbed > 1.5 and time.time() - takeoff_time > 2:
                still_since = still_since or time.time()      # the climb has stopped
            else:
                still_since = None
            if (climbed >= TAKEOFF_ALT - 2 or time.time() - takeoff_time > 90
                    or (still_since and time.time() - still_since > 1.5)):
                state = 'FLYING'
                print(f">>> Takeoff done at {alt:.1f} m, glove control is ON")
    elif state == 'FLYING' and not armed:
        print(f">>> DISARMED IN FLIGHT at {alt:.1f} m (crash or failsafe?).")
        print(">>> Restart everything: close Gazebo and SITL, start Gazebo first, then SITL, then this program.")
        state = 'GROUND'
    elif state == 'LANDING':
        if not armed:
            state = 'GROUND'
            print(">>> Landed")
        else:
            if vz_now > 0.3:
                saw_descent = True                     # the drone really did come down
            if saw_descent and abs(vz_now) < 0.15 and time.time() - land_start > 5:
                land_still = land_still or time.time()  # ...and now it has stopped moving
                if time.time() - land_still > 3.0:
                    print(">>> Touched down but the motors are still on: sending disarm")
                    master.mav.command_long_send(master.target_system, master.target_component,
                                                 mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                                 0, 21196, 0, 0, 0, 0, 0)
                    land_still = None
            else:
                land_still = None

    if state == 'FLYING':
        vx = FWD_SIGN * scale(pitch)
        vy = RIGHT_SIGN * scale(roll)
        send_vel(vx, vy)          # sent only while flying, so it never fights the takeoff climb
    else:
        vx = vy = 0.0

    if time.time() - last_status > 0.5:
        last_status = time.time()
        print(f"{state:8s} alt={alt:5.1f} | pitch={pitch:6.1f} roll={roll:6.1f} | vx={vx:5.1f} vy={vy:5.1f} | {master.flightmode}")