#!/usr/bin/env python3
"""Sim vs real: how big is the healthy torque residual on REAL PX4 flights compared with my Gazebo SITL flights?

Public Holybro X500 V2 logs from PX4 Flight Review (review.px4.io, high-rate logging profile) are compared with the
healthy parts of the Task 2 campaign SITL flights, with the SAME procedure on both, so unknown mass/inertia/thrust scale
of the real drones does not matter:

  1. per axis j in {x, y}: fit  w_dot_j(k) = a_j [B u(k - D)]_j + c_j   by least squares on airborne samples
     (u = PX4's normalized motor commands actuator_motors, first-order lag 20 ms, delay D chosen from 0..8 samples).
     a_j = f_max / J_jj is the thrust-to-angular-acceleration gain, c_j a bias.
  2. residual e_j = w_dot_j - a_j [B u]_j - c_j   [rad/s^2]
  3. normalise by the signature of a total loss of rotor 1 at hover:  s = | (a_x B_x1, a_y B_y1) | * u_hover
     -> NSR(k) = |e_xy(k)| / s.   NSR = 1 means "the healthy residual looks as big as a dead motor".
  4. PSD of w_dot (vibration content).

  .venv/bin/python simreal/real_vs_sim.py
"""
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog
from scipy.signal import welch

HERE = os.path.dirname(os.path.abspath(__file__))
REAL = ["4ccfe3cb", "72b9c2e1", "b2297d72", "d7aa8abe", "d708485d"]     # high-rate X500 V2 logs (see README)


def load(path, sitl=False):
    u = ULog(path, ["vehicle_angular_velocity", "actuator_motors", "vehicle_land_detected"])
    T = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    P = u.initial_parameters
    av, am = T["vehicle_angular_velocity"], T["actuator_motors"]
    ld = T.get("vehicle_land_detected")
    t = av["timestamp"].astype(np.int64)
    wdot = np.column_stack([av[f"xyz_derivative[{k}]"] for k in range(3)])
    U = np.column_stack([np.nan_to_num(am[f"control[{k}]"]) for k in range(4)])
    idx = np.clip(np.searchsorted(am["timestamp"], t, side="right") - 1, 0, None)
    U = U[idx]
    if ld is not None:
        li = np.searchsorted(ld["timestamp"], t, side="right") - 1
        landed = np.where(li >= 0, ld["landed"][np.clip(li, 0, None)], True).astype(bool)
    else:                      # land detector not logged: airborne = motors well above idle
        landed = U.mean(axis=1) < 0.25
    B = np.zeros((2, 4))
    for i in range(4):
        B[:, i] = (-P.get(f"CA_ROTOR{i}_PY", 0.0), P.get(f"CA_ROTOR{i}_PX", 0.0))
    # skip the first 3 s after takeoff (ground contact) and the last 2 s before touchdown
    air = ~landed
    k = np.flatnonzero(np.diff(air.astype(int)) != 0)
    ok = air.copy()
    for kk in k:
        ok[(t > t[kk] - 2e6) & (t < t[kk] + 3e6)] = False
    if sitl:   # Task 2 trials: only the healthy part before the injection marker
        vc = ULog(path, ["vehicle_command"]).data_list[0].data
        mk = (vc["command"] == 31010) & (vc["param1"] == 1)
        if mk.any():
            ok &= t < vc["timestamp"][mk][0] - 50_000
    return dict(t=t * 1e-6, wdot=wdot, U=U, B=B, ok=ok, name=os.path.basename(path)[:8], P=P)


def _lag(t, U, tau):
    dt = np.clip(np.diff(t, prepend=t[0]), 1e-4, 0.02)
    a = dt / (tau + dt)
    Uh = np.zeros_like(U)
    x = U[0].copy()
    for k in range(len(t)):
        x += a[k] * (U[k] - x)
        Uh[k] = x
    return Uh


def residual(fl, taus=(0.01, 0.02, 0.04), max_delay_s=0.06):
    """Fit per log: motor lag tau (grid) and pure delay 0..60 ms (in samples of this log's rate)."""
    t, U, B = fl["t"], fl["U"], fl["B"]
    dt = np.clip(np.diff(t, prepend=t[0]), 1e-4, 0.02)
    ok = fl["ok"]
    best = None
    rate = 1 / np.median(dt)
    for tau in taus:
      Uh = _lag(t, U, tau)
      for D in range(0, int(round(max_delay_s * rate)) + 1, max(1, int(round(0.002 * rate)))):
        Ud = np.roll(Uh, D, axis=0)
        M = Ud @ B.T                      # (n, 2) commanded torque per unit f_max
        e, coef = np.zeros((len(t), 2)), []
        for j in range(2):
            A = np.column_stack([M[ok, j], np.ones(ok.sum())])
            c, *_ = np.linalg.lstsq(A, fl["wdot"][ok, j], rcond=None)
            coef.append(c)
            e[:, j] = fl["wdot"][:, j] - c[0] * M[:, j] - c[1]
        cost = np.mean(np.sum(e[ok] ** 2, axis=1))
        if best is None or cost < best[0]:
            best = (cost, D, np.array(coef), e, tau)
    _, D, coef, e, tau = best
    u_h = np.median(U[ok].mean(axis=1))
    sig = np.hypot(coef[0, 0] * B[0, 0], coef[1, 0] * B[1, 0]) * u_h
    nsr = np.hypot(e[:, 0], e[:, 1]) / sig
    return dict(D=D, tau=tau, delay_ms=D / rate * 1e3, a=coef[:, 0], u_hover=u_h, sig=sig, nsr=nsr[ok], rate=rate,
                wdot_ok=fl["wdot"][ok], minutes=ok.sum() / rate / 60)


def main():
    real = [load(f) for f in sorted(glob.glob(os.path.join(HERE, "real_logs", "*.ulg"))) if os.path.basename(f)[:8] in REAL]
    sitl_files = sorted(glob.glob(os.path.join(HERE, "..", "task2", "logs", "campaign", "*_m*.ulg")))[::5]
    sitl_files.append(os.path.join(HERE, "..", "task2", "logs", "campaign", "healthy.ulg"))   # 11 min, all phases
    sitl = [load(f, sitl=True) for f in sitl_files]
    rows = []
    for group, fls in (("real", real), ("SITL", sitl)):
        for fl in fls:
            if fl["ok"].sum() < 2000:
                continue
            r = residual(fl)
            rows.append(dict(group=group, name=fl["name"], rate=r["rate"], minutes=r["minutes"], delay_ms=r["delay_ms"],
                             u_hover=r["u_hover"], a=r["a"].tolist(), sig=r["sig"],
                             p50=float(np.percentile(r["nsr"], 50)), p99=float(np.percentile(r["nsr"], 99)),
                             p999=float(np.percentile(r["nsr"], 99.9)), max=float(r["nsr"].max()), _r=r))
            print(f"{group:4s} {fl['name']}: {r['rate']:4.0f} Hz, {r['minutes']:4.1f} min airborne, best delay "
                  f"{r['delay_ms']:4.1f} ms, lag {r['tau'] * 1e3:.0f} ms, u_hover {r['u_hover']:.2f}, NSR median {rows[-1]['p50']:.3f} "
                  f"p99 {rows[-1]['p99']:.3f} p99.9 {rows[-1]['p999']:.3f} max {rows[-1]['max']:.2f}")
    for g in ("real", "SITL"):
        rr = [x for x in rows if x["group"] == g]
        allnsr = np.concatenate([x["_r"]["nsr"] for x in rr])
        print(f"== {g}: {len(rr)} flights, {sum(x['minutes'] for x in rr):.1f} min: NSR median {np.median(allnsr):.3f}, "
              f"p99 {np.percentile(allnsr, 99):.3f}, p99.9 {np.percentile(allnsr, 99.9):.3f}")

    pr = {g: np.concatenate([x["_r"]["nsr"] for x in rows if x["group"] == g]) for g in ("real", "SITL")}
    for q in (50, 99, 99.9):
        print(f"ratio real/SITL at p{q}: {np.percentile(pr['real'], q) / np.percentile(pr['SITL'], q):.1f}x")
    clean = np.concatenate([x["_r"]["nsr"] for x in rows if x["group"] == "real" and x["name"] != "4ccfe3cb"])
    print(f"real without 4ccfe3cb: median {np.median(clean):.3f} p99 {np.percentile(clean, 99):.3f} p99.9 {np.percentile(clean, 99.9):.3f}")
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    for g, col in (("SITL", "C0"), ("real", "C3")):
        rr = [x for x in rows if x["group"] == g]
        allnsr = np.sort(np.concatenate([x["_r"]["nsr"] for x in rr]))
        ax[0].semilogx(allnsr, 1 - np.arange(len(allnsr)) / len(allnsr), color=col,
                       label=f"{g} ({len(rr)} flights, {sum(x['minutes'] for x in rr):.0f} min)")
    for v, lab in ((1.0, "total loss of one rotor"), (0.3, "30 % loss (mildest partial)")):
        ax[0].axvline(v, color="k", ls="--", lw=1)
        ax[0].text(v, 3e-5, lab, rotation=90, va="bottom", ha="right", fontsize=8)
    ax[0].set_yscale("log")
    ax[0].set_xlabel("healthy residual / signature of a total rotor loss at hover  (NSR)")
    ax[0].set_ylabel("fraction of airborne samples exceeding")
    ax[0].set_title("Healthy torque residual: real X500 V2 flights vs my Gazebo SITL")
    ax[0].grid(alpha=0.3, which="both")
    ax[0].legend(fontsize=8)
    for g, col in (("SITL", "C0"), ("real", "C3")):
        rr = [x for x in rows if x["group"] == g]
        for i, x in enumerate(rr[:3]):
            wd = x["_r"]["wdot_ok"][:, 0]
            f, p = welch(wd, fs=x["rate"], nperseg=min(4096, len(wd)))
            ax[1].semilogy(f, p, color=col, lw=0.8, alpha=0.8, label=f"{g} {x['name']} ({x['rate']:.0f} Hz)")
    ax[1].set_xlabel("frequency [Hz]")
    ax[1].set_ylabel("PSD of roll angular acceleration [(rad/s^2)^2/Hz]")
    ax[1].set_title("Vibration content of w_dot (what PX4 hands the detector)")
    ax[1].grid(alpha=0.3, which="both")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "real_vs_sim_residual.png"), dpi=110)
    json.dump([{k: v for k, v in x.items() if k != "_r"} for x in rows], open(os.path.join(HERE, "real_vs_sim.json"), "w"),
              indent=1, default=float)
    print("plot: simreal/real_vs_sim_residual.png")


if __name__ == "__main__":
    main()
