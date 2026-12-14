#!/usr/bin/env python3
"""PX4 MAVLink: read-only preflight by default; explicit flight in SITL."""
import argparse
import math
import time
from pymavlink import mavutil

M = mavutil.mavlink
HZ = 20.0
HEIGHT = 1.0
CLIMB = 0.3
HOVER = 5.0
MASK = 0x0DF8
OFFBOARD = (6, 0)
LAND = (4, 6)
REQUIRED_ESTIMATOR_FLAGS = 1 | 2 | 4 | 8 | 32
CONST_POS_MODE = 128
ESTIMATOR_ERROR_FLAGS = 2048 | 4096


def check_estimator_flags(flags, diagnostic_ground=False):
    """Return True for a ground-only constant-position warning."""
    flags = int(flags)
    missing = REQUIRED_ESTIMATOR_FLAGS & ~flags
    if missing:
        raise RuntimeError('Required estimator flags missing: {} (mask={})'.format(flags, missing))
    if flags & ESTIMATOR_ERROR_FLAGS:
        raise RuntimeError('Estimator sensor error: {}'.format(flags))
    if flags & CONST_POS_MODE:
        if not diagnostic_ground:
            raise RuntimeError('Constant position flag: {}'.format(flags))
        return True
    return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sitl', action='store_true',
                        help='Run mission on isolated PX4 SITL (UDP 14540)')
    args = parser.parse_args()
    endpoint = ('udpin:127.0.0.1:14540' if args.sitl
                else 'udpin:127.0.0.1:14551')
    link = mavutil.mavlink_connection(endpoint, source_system=245,
                                     source_component=191)
    messages = {}
    target = None
    last_hb_sent = 0.0
    next_setpoint = 0.0
    last_log = 0.0
    last_pos = None
    origin = None
    z_command = None
    mission_state = 'CONNECT'
    state_since = time.monotonic()
    stable_since = None
    last_request = 0.0
    required = ('HEARTBEAT', 'LOCAL_POSITION_NED', 'ESTIMATOR_STATUS',
                'EXTENDED_SYS_STATE', 'SYS_STATUS')

    def send_hb(now):
        nonlocal last_hb_sent
        if now - last_hb_sent >= 1.0:
            link.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER,
                                    M.MAV_AUTOPILOT_INVALID, 0, 0,
                                    M.MAV_STATE_ACTIVE)
            last_hb_sent = now

    def receive():
        nonlocal target
        for _ in range(200):
            msg = link.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if target is None and kind == 'HEARTBEAT':
                if src[1] == 1 and msg.autopilot == M.MAV_AUTOPILOT_PX4:
                    target = src
            if target is None or src != target:
                continue
            messages[kind] = (time.monotonic(), msg)
            if kind == 'COMMAND_ACK':
                print('[ACK] command={} result={}'.format(msg.command, msg.result))
            elif kind == 'STATUSTEXT':
                print('[PX4]', msg.text)

    def get(kind, max_age):
        item = messages.get(kind)
        if item is None or time.monotonic() - item[0] > max_age:
            raise RuntimeError('Missing/stale ' + kind)
        return item[1]

    def cmd(command, *params):
        values = list(params) + [0] * (7 - len(params))
        link.mav.command_long_send(target[0], target[1], command, 0, *values)

    def mode(main_mode, sub_mode=0):
        cmd(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            main_mode, sub_mode)

    def mode_of(hb):
        return ((hb.custom_mode >> 16) & 255, (hb.custom_mode >> 24) & 255)

    def armed(hb):
        return bool(hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

    def setpoint(now):
        nonlocal next_setpoint
        if now < next_setpoint:
            return
        link.mav.set_position_target_local_ned_send(
            int(now * 1000) & 0xFFFFFFFF, target[0], target[1],
            M.MAV_FRAME_LOCAL_NED, MASK, origin[0], origin[1], z_command,
            0, 0, 0, 0, 0, 0, 0, 0)
        next_setpoint = now + 1.0 / HZ

    def transition(state):
        nonlocal mission_state, state_since
        mission_state = state
        state_since = time.monotonic()
        print('[STATE]', state)

    def validate():
        hb = get('HEARTBEAT', 2.5)
        p = get('LOCAL_POSITION_NED', 0.7)
        e = get('ESTIMATOR_STATUS', 2.0)
        ext = get('EXTENDED_SYS_STATE', 2.0)
        sys = get('SYS_STATUS', 3.0)
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, p.vx, p.vy, p.vz)):
            raise RuntimeError('Non-finite position/velocity')
        # Permit the constant-position flag ONLY for read-only diagnostics
        # on a disarmed vehicle confirmed to be on the ground.
        diagnostic_ground = (not args.sitl and not armed(hb)
                             and ext.landed_state == M.MAV_LANDED_STATE_ON_GROUND)
        if check_estimator_flags(e.flags, diagnostic_ground):
            print('[WARN] Constant position flag on ground: {}'.format(e.flags))
            print('[INFO] Diagnostic mode only; not a flight readiness confirmation.')
        if sys.battery_remaining != -1 and sys.battery_remaining < 30:
            raise RuntimeError('Battery below 30%')
        return hb, p, e, ext, sys

    print('[INFO] Endpoint:', endpoint)
    print('[INFO] Mode:', 'SITL FLIGHT' if args.sitl else 'READ-ONLY CHECK')
    try:
        deadline = time.monotonic() + 15
        while target is None and time.monotonic() < deadline:
            receive()
            time.sleep(0.02)
        if target is None:
            raise RuntimeError('PX4 heartbeat timeout')
        print('[OK] PX4:', target)
        # Request streams only; no parameters are written.
        send_hb(time.monotonic())
        for mid, interval in ((32, 100000), (230, 250000),
                              (245, 250000), (1, 500000)):
            cmd(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, interval)
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            receive()
            send_hb(time.monotonic())
            if all(k in messages for k in required):
                break
            time.sleep(0.02)
        missing = [k for k in required if k not in messages]
        if missing:
            raise RuntimeError('Missing streams: ' + ', '.join(missing))
        hb, p, e, ext, sys = validate()
        print('[CHECK] armed={} landed={} estimator_flags={} battery={}%' .format(
            armed(hb), ext.landed_state, e.flags, sys.battery_remaining))
        print('[CHECK] XYZ = {:.3f}, {:.3f}, {:.3f}'.format(p.x, p.y, p.z))
        if armed(hb) or ext.landed_state != M.MAV_LANDED_STATE_ON_GROUND:
            raise RuntimeError('Expected disarmed vehicle on ground')
        origin = (p.x, p.y, p.z)
        z_command = origin[2]
        print('[PLAN] target Z = {:.3f}'.format(origin[2] - HEIGHT))
        if not args.sitl:
            print('[OK] Read-only check complete. No mode/arm/flight commands sent.')
            print('[INFO] Heading and failsafe require separate validation.')
            return 0
        # The flight sequence is deliberately exposed only through the SITL endpoint.
        transition('WARMUP')
        prev_tick = time.monotonic()
        while True:
            receive()
            now = time.monotonic()
            send_hb(now)
            hb = get('HEARTBEAT', 2.5)
            if mission_state == 'LAND':
                ext = get('EXTENDED_SYS_STATE', 2.0)
                if not armed(hb) and ext.landed_state == M.MAV_LANDED_STATE_ON_GROUND:
                    print('[OK] Landed and disarmed')
                    return 0
                if now - state_since > 40:
                    raise RuntimeError('Landing confirmation timeout')
                if mode_of(hb) == LAND:
                    # PX4 owns landing; no more Offboard setpoints.
                    pass
                elif mode_of(hb) == OFFBOARD:
                    setpoint(now)
                    if now - last_request >= 1.0:
                        mode(*LAND)
                        last_request = now
                else:
                    raise RuntimeError('Mode changed; yielding control')
                time.sleep(0.005)
                continue
            hb, p, e, ext, sys = validate()
            dt = min(max(now - prev_tick, 0.0), 0.1)
            prev_tick = now
            elapsed = now - state_since
            if mission_state in ('ARM', 'TAKEOFF', 'HOVER') and mode_of(hb) != OFFBOARD:
                raise RuntimeError('OFFBOARD exited; yielding control')
            if mission_state in ('WARMUP', 'SET_MODE') and armed(hb):
                raise RuntimeError('Unexpected ARM')
            if mission_state in ('TAKEOFF', 'HOVER'):
                if not armed(hb):
                    raise RuntimeError('Unexpected disarm')
                height = origin[2] - p.z
                drift = math.hypot(p.x - origin[0], p.y - origin[1])
                if height > 1.25 or drift > 0.6:
                    raise RuntimeError('Height/drift envelope exceeded')
            if mission_state == 'WARMUP' and elapsed >= 3.0:
                mode(*OFFBOARD)
                transition('SET_MODE')
            elif mission_state == 'SET_MODE':
                if mode_of(hb) == OFFBOARD:
                    cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                    transition('ARM')
                elif elapsed > 5:
                    raise RuntimeError('OFFBOARD confirmation timeout')
            elif mission_state == 'ARM':
                if armed(hb):
                    transition('TAKEOFF')
                elif elapsed > 5:
                    raise RuntimeError('ARM confirmation timeout')
            elif mission_state == 'TAKEOFF':
                z_command = max(origin[2] - HEIGHT, z_command - CLIMB * dt)
                if (abs(p.z - (origin[2] - HEIGHT)) <= 0.15
                        and abs(p.vz) <= 0.2
                        and abs(z_command - (origin[2] - HEIGHT)) < 0.001):
                    stable_since = now
                    transition('HOVER')
                elif elapsed > 15:
                    raise RuntimeError('Takeoff timeout')
            elif mission_state == 'HOVER':
                if abs(p.z - (origin[2] - HEIGHT)) > 0.15 or abs(p.vz) > 0.2:
                    stable_since = None
                elif stable_since is None:
                    stable_since = now
                elif now - stable_since >= HOVER:
                    mode(*LAND)
                    last_request = now
                    transition('LAND')
                if elapsed > 20:
                    raise RuntimeError('Hover stabilization timeout')
            if mission_state != 'LAND':
                setpoint(now)
            if now - last_log >= 1:
                print('[{}] h={:.2f} m z_sp={:.3f}'.format(
                    mission_state, origin[2] - p.z, z_command))
                last_log = now
            time.sleep(0.005)
    except (Exception, KeyboardInterrupt) as exc:
        print('[ABORT]', repr(exc))
        if args.sitl:
            print('[INFO] No further setpoints; PX4 configured failsafe owns recovery.')
        else:
            print('[INFO] Diagnostic stopped; no mode/arm/flight commands sent.')
        return 1
    finally:
        link.close()


if __name__ == '__main__':
    raise SystemExit(main())
