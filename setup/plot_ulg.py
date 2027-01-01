#!/usr/bin/env python3
"""Plot a PX4 .ulg log: altitude, attitude, body rates, motor outputs; mark the injected motor failure.

  .venv/bin/python setup/plot_ulg.py                # newest log in PX4 SITL rootfs
  .venv/bin/python setup/plot_ulg.py path/to/log.ulg -o out.png
"""
import argparse
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

SITL_LOGS = os.path.expanduser("~/PX4-Autopilot/build/px4_sitl_default/rootfs/log")


def topic(ulog, name, multi_id=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == multi_id:
            return d.data
    return None


def quat_to_euler(q0, q1, q2, q3):
    roll = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1**2 + q2**2))
    pitch = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1))
    yaw = np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2**2 + q3**2))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg", nargs="?")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    path = a.ulg or max(glob.glob(f"{SITL_LOGS}/**/*.ulg", recursive=True), key=os.path.getmtime)
    out = a.out or os.path.splitext(os.path.basename(path))[0] + ".png"
    ulog = ULog(path)
    t0 = ulog.start_timestamp
    sec = lambda d: (d["timestamp"] - t0) * 1e-6

    pos = topic(ulog, "vehicle_local_position")
    att = topic(ulog, "vehicle_attitude")
    rates = topic(ulog, "vehicle_angular_velocity")
    mot = topic(ulog, "actuator_motors")
    ca = topic(ulog, "control_allocator_status")

    # failure injection time = first sample where the allocator's motor_stop_mask goes non-zero
    t_fail = None
    if ca is not None and "motor_stop_mask" in ca:
        idx = np.flatnonzero(ca["motor_stop_mask"] != 0)
        if idx.size:
            t_fail = sec(ca)[idx[0]]

    fig, ax = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
    ax[0].plot(sec(pos), -pos["z"], label="altitude (up)")
    ax[0].plot(sec(pos), pos["x"], label="x (north)")
    ax[0].plot(sec(pos), pos["y"], label="y (east)")
    ax[0].set_ylabel("position [m]")

    r, p, y = quat_to_euler(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
    for v, n in ((r, "roll"), (p, "pitch"), (y, "yaw")):
        ax[1].plot(sec(att), v, label=n)
    ax[1].set_ylabel("attitude [deg]")

    for i, n in enumerate("pqr"):
        ax[2].plot(sec(rates), rates[f"xyz[{i}]"], label=f"{n} (body {'xyz'[i]})")
    ax[2].set_ylabel("body rate [rad/s]")

    for i in range(4):
        ax[3].plot(sec(mot), mot[f"control[{i}]"], label=f"motor {i + 1}")
    ax[3].set_ylabel("motor cmd [0..1]")
    ax[3].set_xlabel("time since log start [s]")

    for a_ in ax:
        if t_fail is not None:
            a_.axvline(t_fail, color="r", ls="--", lw=1)
        a_.grid(alpha=0.3)
        a_.legend(loc="upper left", fontsize=8)
    title = os.path.basename(path)
    if t_fail is not None:
        title += f"   (red: motor failure injected at t={t_fail:.2f} s)"
        ax[0].set_xlim(max(0, t_fail - 15), t_fail + 10)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"log: {path}\nplot: {out}\nfailure at: {t_fail}")


if __name__ == "__main__":
    main()
