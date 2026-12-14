
import time
from pymavlink import mavutil

master = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551",
    source_system=245,
    source_component=191
)

print("[INFO] Waiting for PX4...")

deadline = time.monotonic() + 15

while time.monotonic() < deadline:
    hb = master.recv_match(
        type="HEARTBEAT",
        blocking=True,
        timeout=1
    )

    if hb is not None:
        if (hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4
                and hb.get_srcComponent() == 1):
            break
else:
    master.close()
    raise SystemExit("[ERROR] PX4 heartbeat timeout")

SYS = hb.get_srcSystem()
COMP = hb.get_srcComponent()

print("[OK] PX4 connected via UDP")
print("System ID:", SYS)
print("Component ID:", COMP)

master.mav.heartbeat_send(
    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
    0, 0,
    mavutil.mavlink.MAV_STATE_ACTIVE
)

master.mav.command_long_send(
    SYS, COMP,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
    0, 32, 100000, 0, 0, 0, 0, 0
)

try:
    while True:
        msg = master.recv_match(
            type=["LOCAL_POSITION_NED", "COMMAND_ACK"],
            blocking=True,
            timeout=2
        )

        if msg is None:
            print("[WARNING] Timeout")
            continue

        if msg.get_srcSystem() != SYS:
            continue

        if msg.get_type() == "LOCAL_POSITION_NED":
            print(
                "X: {:.3f} | Y: {:.3f} | Z: {:.3f}"
                .format(msg.x, msg.y, msg.z)
            )
        else:
            print(msg)

except KeyboardInterrupt:
    print("\n[INFO] Disconnected")

finally:
    master.close()

