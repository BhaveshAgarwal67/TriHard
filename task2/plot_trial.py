#!/usr/bin/env python3
"""Plot one Task 2 trial from its .ulg: detector statistic vs threshold, residual, ESC speed vs command, motor commands
and ground-truth attitude, with the injection marker (vehicle_command 31010) and the onboard detection / root-cause
times (motor_fault_status).

  .venv/bin/python task2/plot_trial.py task2/logs/campaign/hover_stop_m1.ulg [more.ulg ...]
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

NAMES = {0: "none", 1: "stop", 2: "prop loss", 3: "partial", 4: "intermittent", 5: "total (IMU only)"}


def plot(path):
    u = ULog(path)
    T = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    P = u.initial_parameters
    vc, s = T["vehicle_command"], T["motor_fault_status"]
    mk = (vc["command"] == 31010) & (vc["param1"] == 1)
    t_inj = vc["timestamp"][mk][0] * 1e-6
    inj_motor, inj_type, sev = int(vc["param2"][mk][0]), int(vc["param3"][mk][0]), float(vc["param4"][mk][0])
    ts = s["timestamp_sample"] * 1e-6 - t_inj
    win = (ts > -1.0) & (ts < 1.5)
    st = s["state"]
    k_det = [k for k in np.flatnonzero(np.diff(st.astype(int), prepend=0) > 0) if st[k] == 1 and ts[k] >= 0]
    k_cls = [k for k in np.flatnonzero(np.diff(st.astype(int), prepend=0) > 0) if st[k] == 2 and ts[k] >= 0]

    fig, ax = plt.subplots(5, 1, figsize=(11, 13), sharex=True)
    ax[0].plot(ts[win], s["stat"][win], "k", lw=1, label="|r_xy|  (decision statistic)")
    ax[0].axhline(P.get("FD_THR", 0.3), color="r", ls="--", lw=1, label=f"FD_THR = {P.get('FD_THR', 0.3):.3f} N m")
    ax[0].set_ylabel("N m")
    for j, n in enumerate("xyz"):
        ax[1].plot(ts[win], s[f"residual[{j}]"][win], lw=0.9, label=f"r_{n} (FRD)")
    ax[1].set_ylabel("residual [N m]")
    am, es = T["actuator_motors"], T["esc_status"]
    ta = am["timestamp"] * 1e-6 - t_inj
    te = es["timestamp"] * 1e-6 - t_inj
    wa, we = (ta > -1) & (ta < 1.5), (te > -1) & (te < 1.5)
    wmin, wmax = P.get("FD_WMIN", 150.0), P.get("FD_WMAX", 1250.0)
    for i in range(4):
        w_cmd = wmin + np.clip(np.nan_to_num(am[f"control[{i}]"]), 0, 1) * (wmax - wmin)
        ax[2].plot(te[we], es[f"esc[{i}].esc_rpm"][we], color=f"C{i}", lw=1, label=f"motor {i + 1} ESC speed")
        ax[2].plot(ta[wa], w_cmd[wa], color=f"C{i}", lw=0.7, ls=":")
        ax[3].plot(ta[wa], am[f"control[{i}]"][wa], color=f"C{i}", lw=1, label=f"motor {i + 1}")
    ax[2].set_ylabel("rotor speed [rad/s]\n(solid ESC, dotted cmd)")
    ax[3].set_ylabel("PX4 motor command [0..1]")
    ga = T["vehicle_attitude_groundtruth"]
    tg = ga["timestamp"] * 1e-6 - t_inj
    wg = (tg > -1) & (tg < 1.5)
    q0, q1, q2, q3 = (ga[f"q[{k}]"] for k in range(4))
    roll = np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))
    ax[4].plot(tg[wg], roll[wg], label="roll (ground truth)")
    ax[4].plot(tg[wg], pitch[wg], label="pitch (ground truth)")
    ax[4].set_ylabel("deg")
    ax[4].set_xlabel("time since fault injection [s]")
    title = f"injected: motor {inj_motor} {NAMES[inj_type]}" + (f" (thrust x{sev:.2f})" if inj_type == 3 else "")
    if k_det:
        k = k_det[0]
        title += f"\ndetected +{ts[k] * 1e3:.0f} ms: motor {s['motor'][k]}"
        for a in ax:
            a.axvline(ts[k], color="m", ls=":", lw=1.5)
    if k_cls:
        k = k_cls[0]
        title += (f";  root cause +{ts[k] * 1e3:.0f} ms: {NAMES[int(s['fault_type'][k])]} "
                  f"(loss {s['loss_est'][k]:.2f}, ESC speed ratio {s['rpm_ratio'][k]:.2f})")
        for a in ax:
            a.axvline(ts[k], color="g", ls=":", lw=1.5)
    for a in ax:
        a.axvline(0, color="r", ls="--", lw=1.2)
        a.grid(alpha=0.3)
        a.legend(loc="upper left", fontsize=8, ncol=2)
    fig.suptitle(f"{os.path.basename(path)}   (red = injection, magenta = detection, green = root cause)\n{title}",
                 fontsize=10)
    fig.tight_layout()
    out = os.path.splitext(path)[0] + ".png"
    fig.savefig(out, dpi=100)
    plt.close(fig)
    print(out)


if __name__ == "__main__":
    for p in sys.argv[1:]:
        plot(p)
