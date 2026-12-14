
#!/usr/bin/env python3

import time
import math
from pymavlink import mavutil

# ==========================================
# Configuration
# ==========================================

CONNECTION = "udpin:127.0.0.1:14551"

SOURCE_SYSTEM = 245
SOURCE_COMPONENT = 191

RATE = 20
WARMUP_TIME = 3.0
TEST_DURATION = 30.0
HEARTBEAT_TIMEOUT = 3.0

PX4_MODE_OFFBOARD = 6

MAV = mavutil.mavlink

# Position control only
TYPE_MASK = 0x0DF8

# ==========================================
# MAVLink connection
# ==========================================

print("[INFO] Connecting to MAVLink Router...")
print("[INFO] Endpoint:", CONNECTION)

master = mavutil.mavlink_connection(
    CONNECTION,
    source_system=SOURCE_SYSTEM,
    source_component=SOURCE_COMPONENT
)

# ==========================================
# Wait for PX4 heartbeat
# ==========================================

print("[INFO] Waiting for PX4 heartbeat...")

heartbeat = None
deadline = time.monotonic() + 15

while time.monotonic() < deadline:

    msg = master.recv_match(
        type="HEARTBEAT",
        blocking=True,
        timeout=0.5
    )

    if msg is None:
        continue

    if (
        msg.autopilot == MAV.MAV_AUTOPILOT_PX4
        and msg.get_srcComponent() == 1
    ):
        heartbeat = msg
        break

if heartbeat is None:
    master.close()
    raise SystemExit("[ERROR] PX4 heartbeat timeout")

TARGET_SYSTEM = heartbeat.get_srcSystem()
TARGET_COMPONENT = heartbeat.get_srcComponent()

print("[OK] PX4 connected")
print("[INFO] System ID:", TARGET_SYSTEM)
print("[INFO] Component ID:", TARGET_COMPONENT)

# ==========================================
# Safety check
# ==========================================

if heartbeat.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED:
    master.close()
    raise SystemExit("[ERROR] Vehicle must be disarmed")

print("[OK] Vehicle is DISARMED")

# ==========================================
# Functions
# ==========================================

def send_heartbeat():

    master.mav.heartbeat_send(
        MAV.MAV_TYPE_ONBOARD_CONTROLLER,
        MAV.MAV_AUTOPILOT_INVALID,
        0,
        0,
        MAV.MAV_STATE_ACTIVE
    )


def request_local_position():

    master.mav.command_long_send(
        TARGET_SYSTEM,
        TARGET_COMPONENT,
        MAV.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        32,
        100000,
        0, 0, 0, 0, 0
    )


def send_position(x, y, z):

    master.mav.set_position_target_local_ned_send(
        0,
        TARGET_SYSTEM,
        TARGET_COMPONENT,
        MAV.MAV_FRAME_LOCAL_NED,
        TYPE_MASK,

        # Position
        x, y, z,

        # Velocity
        0, 0, 0,

        # Acceleration
        0, 0, 0,

        # Yaw and yaw rate
        0, 0
    )


def enable_offboard():

    print("[INFO] Requesting OFFBOARD mode...")

    master.mav.command_long_send(
        TARGET_SYSTEM,
        TARGET_COMPONENT,
        MAV.MAV_CMD_DO_SET_MODE,
        0,
        MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        PX4_MODE_OFFBOARD,
        0, 0, 0, 0, 0
    )


# ==========================================
# Request local position
# ==========================================

send_heartbeat()
request_local_position()

print("[INFO] Waiting for LOCAL_POSITION_NED...")

position = None
deadline = time.monotonic() + 10

while time.monotonic() < deadline:

    msg = master.recv_match(
        type=["LOCAL_POSITION_NED", "HEARTBEAT"],
        blocking=True,
        timeout=0.5
    )

    if msg is None:
        continue

    if (
        msg.get_srcSystem() != TARGET_SYSTEM
        or msg.get_srcComponent() != TARGET_COMPONENT
    ):
        continue

    if msg.get_type() == "HEARTBEAT":
        if msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED:
            master.close()
            raise SystemExit("[ERROR] Unexpected ARM")

    elif msg.get_type() == "LOCAL_POSITION_NED":
        position = msg
        break

if position is None:
    master.close()
    raise SystemExit("[ERROR] No local position")

# Save current position.
# No takeoff or movement target.

target_x = position.x
target_y = position.y
target_z = position.z

if not all(math.isfinite(v) for v in (
    target_x, target_y, target_z
)):
    master.close()
    raise SystemExit("[ERROR] Invalid local position")

print("[OK] Local position received")

print(
    "[TARGET] X: {:.3f} Y: {:.3f} Z: {:.3f}"
    .format(target_x, target_y, target_z)
)

# ==========================================
# Offboard test
# ==========================================

print("[INFO] Starting setpoint stream")
print("[INFO] Rate: {} Hz".format(RATE))
print("[INFO] ARM will NOT be requested")

start_time = time.monotonic()

last_px4_heartbeat = start_time
last_position = start_time
last_heartbeat_sent = 0
last_print = 0

offboard_requested = False
offboard_confirmed = False

next_setpoint = start_time

try:

    while time.monotonic() - start_time < TEST_DURATION:

        now = time.monotonic()
        elapsed = now - start_time

        # ==================================
        # Read incoming MAVLink messages
        # ==================================

        for _ in range(200):

            msg = master.recv_match(blocking=False)

            if msg is None:
                break

            if (
                msg.get_srcSystem() != TARGET_SYSTEM
                or msg.get_srcComponent() != TARGET_COMPONENT
            ):
                continue

            msg_type = msg.get_type()

            if msg_type == "HEARTBEAT":

                last_px4_heartbeat = time.monotonic()

                if (
                    msg.base_mode
                    & MAV.MAV_MODE_FLAG_SAFETY_ARMED
                ):
                    raise RuntimeError("Unexpected ARM")

                main_mode = (msg.custom_mode >> 16) & 0xFF

                if main_mode == PX4_MODE_OFFBOARD:

                    if not offboard_confirmed:
                        print("[OK] OFFBOARD ACTIVE")
                        offboard_confirmed = True

                elif offboard_confirmed:
                    raise RuntimeError("OFFBOARD exited")

            elif msg_type == "COMMAND_ACK":

                print(
                    "[ACK] Command: {} Result: {}"
                    .format(msg.command, msg.result)
                )

                if (
                    msg.command == MAV.MAV_CMD_DO_SET_MODE
                    and msg.result != MAV.MAV_RESULT_ACCEPTED
                ):
                    raise RuntimeError("OFFBOARD rejected")

            elif msg_type == "STATUSTEXT":

                print("[PX4]", msg.text)

            elif msg_type == "LOCAL_POSITION_NED":

                if not all(math.isfinite(v) for v in (
                    msg.x, msg.y, msg.z
                )):
                    raise RuntimeError("Invalid position")

                position = msg
                last_position = time.monotonic()

        # ==================================
        # Connection watchdog
        # ==================================

        now = time.monotonic()

        if now - last_px4_heartbeat > HEARTBEAT_TIMEOUT:
            raise RuntimeError("PX4 heartbeat lost")

        if now - last_position > 2.0:
            raise RuntimeError("Local position timeout")

        # ==================================
        # Send position setpoint at 20 Hz
        # ==================================

        if now >= next_setpoint:

            send_position(
                target_x,
                target_y,
                target_z
            )

            next_setpoint = now + 1.0 / RATE

        # ==================================
        # Companion heartbeat at 1 Hz
        # ==================================

        if now - last_heartbeat_sent >= 1.0:

            send_heartbeat()
            last_heartbeat_sent = now

        # ==================================
        # Request Offboard after warmup
        # ==================================

        if elapsed >= WARMUP_TIME and not offboard_requested:

            enable_offboard()
            offboard_requested = True

        if elapsed > WARMUP_TIME + 5 and not offboard_confirmed:
            raise RuntimeError("OFFBOARD confirmation timeout")

        # ==================================
        # Print telemetry
        # ==================================

        if now - last_print >= 1.0:

            print(
                "[{:.1f}s] X: {:.3f} Y: {:.3f} Z: {:.3f}"
                " | OFFBOARD: {}"
                .format(
                    elapsed,
                    position.x,
                    position.y,
                    position.z,
                    offboard_confirmed
                )
            )

            last_print = now

        time.sleep(0.005)

    if offboard_confirmed:
        print("[OK] OFFBOARD test completed")
    else:
        print("[ERROR] OFFBOARD not confirmed")

except KeyboardInterrupt:

    print("\n[INFO] Test interrupted")

except Exception as error:

    print("[ERROR]", error)

finally:

    master.close()

    print("[INFO] Setpoint stream stopped")
    print("[INFO] Return to Position Mode using RC")
    print("[INFO] Disconnected")

