#!/usr/bin/env python3
"""Step 0 smoke test: take off, kill one motor mid-air, watch the stock PX4 controller fail.

Run SITL first (setup/run_sitl.sh), then:  .venv/bin/python setup/crash_test.py --motor 1
Uses MAV_CMD_INJECT_FAILURE (420), the same path as the PX4 shell command `failure motor off -i N`.
"""
import argparse
import math
import threading
import time

from pymavlink import mavutil

FAILURE_UNIT_SYSTEM_MOTOR = 101
FAILURE_TYPE_OK, FAILURE_TYPE_OFF = 0, 1


def cmd(m, command, *params):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, command, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    return ack.result if ack and ack.command == command else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udp:127.0.0.1:14540")
    ap.add_argument("--motor", type=int, default=1, help="1..4")
    ap.add_argument("--alt", type=float, default=10.0)
    ap.add_argument("--hover", type=float, default=8.0, help="seconds of hover before failure")
    ap.add_argument("--watch", type=float, default=10.0, help="seconds to watch after failure")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.url)
    m.wait_heartbeat(timeout=60)
    print(f"connected to sys {m.target_system}")

    def gcs_heartbeat():  # PX4 refuses to arm without a GCS link
        while True:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.5)
    threading.Thread(target=gcs_heartbeat, daemon=True).start()
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)

    # wait for a position estimate (EKF ready) before arming
    while True:
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        if msg and msg.lat != 0:
            break

    for _ in range(30):  # preflight checks may need a few seconds
        if cmd(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) == 0:
            break
        time.sleep(1)
    else:
        raise SystemExit("arming failed")
    print("armed")
    cmd(m, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, -1, 0, 0, math.nan, math.nan, math.nan, a.alt)

    def track(seconds, label):
        t_end, z_min, z_max, tilt_max = time.time() + seconds, 1e9, -1e9, 0.0
        while time.time() < t_end:
            msg = m.recv_match(type=["LOCAL_POSITION_NED", "ATTITUDE"], blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == "LOCAL_POSITION_NED":
                z_min, z_max = min(z_min, -msg.z), max(z_max, -msg.z)
            else:
                tilt = math.degrees(math.acos(max(-1, min(1, math.cos(msg.roll) * math.cos(msg.pitch)))))
                tilt_max = max(tilt_max, tilt)
        print(f"[{label}] alt range {z_min:.2f}..{z_max:.2f} m, max tilt {tilt_max:.1f} deg")
        return z_min, tilt_max

    track(a.hover + 6, "takeoff+hover")
    t_inj = time.time()
    res = cmd(m, mavutil.mavlink.MAV_CMD_INJECT_FAILURE, FAILURE_UNIT_SYSTEM_MOTOR, FAILURE_TYPE_OFF, a.motor)
    print(f"injected motor {a.motor} OFF (ack result={res}) at t={t_inj:.2f}")
    z_min, tilt_max = track(a.watch, "after failure")
    print("RESULT:", "CRASHED/LOST CONTROL" if z_min < 1.0 or tilt_max > 60 else "still flying")

    cmd(m, mavutil.mavlink.MAV_CMD_INJECT_FAILURE, FAILURE_UNIT_SYSTEM_MOTOR, FAILURE_TYPE_OK, a.motor)
    cmd(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)  # force disarm


if __name__ == "__main__":
    main()
