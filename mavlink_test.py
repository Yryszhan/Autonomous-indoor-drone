
import time
from pymavlink import mavutil

PORT = "/dev/ttyTHS1"
BAUD = 115200

print("[INFO] Connecting to Pixhawk...")

master = mavutil.mavlink_connection(
    PORT,
    baud=BAUD,
    source_system=245,
    source_component=191
)

heartbeat = master.wait_heartbeat(timeout=10)

if heartbeat is None:
    print("[ERROR] Heartbeat timeout")
    master.close()
    raise SystemExit(1)

print("[OK] Heartbeat received")
print("System ID:", master.target_system)
print("Component ID:", master.target_component)
print("Flight mode:", master.flightmode)

# Test Jetson -> Pixhawk communication
master.mav.param_request_read_send(
    master.target_system,
    master.target_component,
    b"SYS_AUTOSTART",
    -1
)

# Request LOCAL_POSITION_NED at 10 Hz
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
    0,
    32, 100000, 0, 0, 0, 0, 0
)

print("[INFO] Reading telemetry...")

try:
    while True:
        msg = master.recv_match(
            type=[
                "LOCAL_POSITION_NED",
                "PARAM_VALUE",
                "COMMAND_ACK",
                "STATUSTEXT"
            ],
            blocking=True,
            timeout=2
        )

        if msg is None:
            print("[WARNING] Telemetry timeout")
            continue

        if msg.get_type() == "LOCAL_POSITION_NED":
            print(
                "X: {:.3f} | Y: {:.3f} | Z: {:.3f} m"
                .format(msg.x, msg.y, msg.z)
            )

        elif msg.get_type() == "PARAM_VALUE":
            print("[OK] PARAM response:", msg)

        else:
            print(msg)

except KeyboardInterrupt:
    print("\n[INFO] Disconnected")

finally:
    master.close()

