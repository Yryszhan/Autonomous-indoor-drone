import time
import math
from pymavlink import mavutil

m = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551",
    source_system=245,
    source_component=191
)

M = mavutil.mavlink

# Configuration
HEIGHT = 1.0
HOVER_TIME = 10.0

hb = None
pos = None
hb_time = pos_time = 0
last_tx = 0
target = None

def armed():
    return bool(hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

def mode():
    return ((hb.custom_mode >> 16) & 255,
            (hb.custom_mode >> 24) & 255)

def command(cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(1, 1, cmd, 0, *p)

def step():
    global hb, pos, hb_time, pos_time, last_tx

    now = time.monotonic()

    for _ in range(100):
        msg = m.recv_match(blocking=False)

        if msg is None:
            break

        if (msg.get_srcSystem(), msg.get_srcComponent()) != (1, 1):
            continue

        if msg.get_type() == "HEARTBEAT":
            hb, hb_time = msg, now

        elif msg.get_type() == "LOCAL_POSITION_NED":
            pos, pos_time = msg, now

    if hb is not None and now - hb_time > 3:
        raise RuntimeError("Heartbeat lost")

    if target is not None:
        if now - pos_time > 1:
            raise RuntimeError("Position lost")

        m.mav.set_position_target_local_ned_send(
            0, 1, 1,
            M.MAV_FRAME_LOCAL_NED,
            0x0DF8,
            *target,
            0, 0, 0,
            0, 0, 0,
            0, 0
        )

    if now - last_tx >= 1:
        m.mav.heartbeat_send(
            M.MAV_TYPE_ONBOARD_CONTROLLER,
            M.MAV_AUTOPILOT_INVALID,
            0, 0, M.MAV_STATE_ACTIVE
        )
        last_tx = now

    time.sleep(0.05)

def wait_until(condition, timeout, flying=False):
    end = time.monotonic() + timeout

    while time.monotonic() < end:
        step()

        if flying:
            if not armed() or mode()[0] != 6:
                raise RuntimeError("Offboard interrupted")

            if z0 - pos.z > HEIGHT + 0.3:
                raise RuntimeError("Altitude limit exceeded")

        if condition():
            return

    raise RuntimeError("Timeout")

try:
    print("[INFO] Connecting...")
    wait_until(lambda: hb is not None, 10)

    if armed():
        raise RuntimeError("Already armed")

    command(M.MAV_CMD_SET_MESSAGE_INTERVAL, 32, 100000)
    wait_until(lambda: pos is not None, 10)

    x0, y0, z0 = pos.x, pos.y, pos.z

    if not all(math.isfinite(v) for v in (x0, y0, z0)):
        raise RuntimeError("Invalid position")

    target = (x0, y0, z0)

    print("[INFO] Sending setpoints")
    start = time.monotonic()
    wait_until(lambda: time.monotonic() - start >= 3, 4)

    print("[INFO] OFFBOARD")
    command(M.MAV_CMD_DO_SET_MODE, 1, 6, 0)
    wait_until(lambda: mode()[0] == 6, 5)

    print("[INFO] ARM")
    command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    wait_until(armed, 5)

    print("[INFO] TAKEOFF 1 meter")
    target = (x0, y0, z0 - HEIGHT)

    wait_until(
        lambda: abs(pos.z - target[2]) < 0.15,
        15,
        flying=True
    )

    print("[INFO] HOVER 5 seconds")
    start = time.monotonic()

    wait_until(
        lambda: time.monotonic() - start >= HOVER_TIME,
        6,
        flying=True
    )

    print("[INFO] LANDING")
    command(M.MAV_CMD_DO_SET_MODE, 1, 4, 6)
    wait_until(lambda: mode() == (4, 6), 3)

    target = None
    wait_until(lambda: not armed(), 30)

    print("[OK] Flight completed. Disarmed.")

except (Exception, KeyboardInterrupt) as e:
    print("[ABORT]", e)
    print("[INFO] Stopping setpoints. PX4 failsafe.")

finally:
    m.close()
