# Autonomous Indoor Drone v1.0

A GPS-denied quadrotor research project using PX4, optical flow, a range sensor, and an NVIDIA Jetson Nano companion computer. The first flight milestone is autonomous takeoff, a five-second hover, and automatic landing using MAVLink and Python without ROS 2 or DDS.

**Milestone:** V1.0 — two successful indoor flight runs reported on December 14, 2026.

![Autonomous indoor drone — front view](docs/images/drone-front.jpg)

[Watch the flight demonstration on YouTube](https://youtu.be/FS61QKAdIMk)

## Hardware

| Component | Configuration |
| --- | --- |
| Airframe | F450 quadrotor |
| Flight controller | Pixhawk 6C |
| Autopilot | Custom PX4 v1.18.0 |
| Companion computer | NVIDIA Jetson Nano, 4 GB RAM |
| Operating system | Ubuntu 18.04.6 LTS / L4T R32.7.6 |
| Power mode | 5 W during setup |
| Local navigation | Optical flow, downward range sensor, EKF2 |
| Ground station | QGroundControl over Wi-Fi |
| Manual radio | RadioMaster TX16S / ELRS |
| Software | Python 3.6.9, PyMAVLink 2.4.37, PySerial 3.5, MAVLink Router v3 |

## Hardware photographs

<p align="center">
  <img src="docs/images/drone-overview.jpg" width="48%" alt="Assembled F450 quadrotor">
  <img src="docs/images/drone-electronics.jpg" width="48%" alt="Jetson Nano and Pixhawk 6C mounting">
</p>

<p align="center">
  <img src="docs/images/drone-underside.jpg" width="70%" alt="Underside, battery and downward-facing sensors">
</p>

The current assembly uses a raised 3D-printed mounting platform for the Jetson Nano, above the Pixhawk flight controller.

## System architecture

```mermaid
flowchart TD
    S[Optical flow and range sensor] --> P[Pixhawk 6C / PX4 / EKF2]
    P --> M[ESCs and motors]
    P <-->|TELEM3 / UART 115200| J[Jetson Nano / MAVLink Router]
    J <-->|Local UDP 14551| A[Python flight application]
    J <-->|Wi-Fi / UDP 14550| Q[QGroundControl]
```

PX4 performs estimation, stabilization and motor control. The companion computer runs the flight application locally and supplies position setpoints. MAVLink Router owns the serial port, so telemetry and Python can coexist without competing for UART access.

## Repository layout

```text
autonomous-indoor-drone/
├── README.md
├── .gitignore
├── requirements.txt
├── simple_flight.py           # V1.0 flight demonstration
├── autonomous_flight.py       # Extended diagnostics / simulation experiment
├── offboard_test.py           # Offboard bench test, no ARM
├── udp_test.py                # Local UDP telemetry test
├── mavlink_test.py            # Direct UART diagnostic
├── config/
│   └── mavlink-router.conf.example
└── docs/
    └── images/
        ├── drone-front.jpg
        ├── drone-overview.jpg
        ├── drone-electronics.jpg
        └── drone-underside.jpg
```

## Communication setup

| Interface | Endpoint |
| --- | --- |
| PX4 TELEM3 | Jetson `/dev/ttyTHS1`, 115200 baud |
| Python | `udpin:127.0.0.1:14551` |
| QGroundControl | Ground station IP, UDP 14550 |

See [MAVLink Router example configuration](config/mavlink-router.conf.example). Replace the example ground-station IP with the actual address on your trusted local network. The runtime configuration is `/etc/mavlink-router/main.conf` on the Jetson.

Check the service and the serial-port owner while the aircraft is disarmed:

```bash
sudo systemctl status mavlink-router.service
sudo fuser -v /dev/ttyTHS1
```

Only MAVLink Router should own the UART during normal operation. The direct UART diagnostic must not run concurrently with the router.

## Flight demonstration — V1.0

[![Watch the autonomous flight demonstration](https://img.youtube.com/vi/FS61QKAdIMk/hqdefault.jpg)](https://youtu.be/FS61QKAdIMk)

[Watch on YouTube](https://youtu.be/FS61QKAdIMk)

The Python application requests Offboard mode, arms the vehicle, commands a 1 m climb relative to the initial local NED position, waits until the estimated height is within tolerance, holds for five seconds, and requests PX4 Land mode. PX4 handles disarming after landing.

```text
[INFO] Connecting...
[INFO] Sending setpoints
[INFO] OFFBOARD
[INFO] ARM
[INFO] TAKEOFF 1 meter
[INFO] HOVER 5 seconds
[INFO] LANDING
[OK] Flight completed. Disarmed.
```

The above is the reported terminal output from the successful physical flight tests on December 14, 2026. Independent ULog analysis and measured position accuracy are not yet available. Two successful runs demonstrate basic functionality, not fault tolerance or flight certification.

**Safety:** `simple_flight.py` sends actual arming and flight commands. It is not a read-only diagnostic. Test modifications in simulation and on a propeller-free bench first; validate local position, heading, failsafe and manual override before powered flight in a controlled area. Never run the flight script automatically at boot. MAVLink UDP is not encrypted; use a trusted, isolated network.

## Roadmap

- [x] GPS-denied local position hold
- [x] Jetson Nano integration
- [x] Wireless QGroundControl telemetry
- [x] MAVLink Router and local Python UDP
- [x] Offboard control
- [x] Autonomous takeoff, hover and landing demonstration
- [ ] Analyze ULog and quantify flight accuracy
- [ ] Validate recovery and manual override under fault conditions
- [ ] Autonomous local XY waypoint navigation
- [ ] Intel RealSense integration and visual odometry
- [ ] SLAM, mapping and obstacle avoidance

## Author

Yryszhan Sansyzbay — robotics and embedded systems engineering.

## Project status

Experimental research prototype. No software license has been selected yet.
