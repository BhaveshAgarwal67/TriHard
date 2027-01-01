#!/usr/bin/env python3
"""Sim vs real: how does the shipped onboard detector degrade under real-world effects?

The 80 Task 2 campaign SITL flights are replayed (task2/fdi_replay.py, validated against the onboard module) with one
effect added at a time:
  real_noise:<log>   the healthy residual of a REAL X500 V2 flight (simreal/real_vs_sim.py), as a time series,
                     normalised by its total-loss signature and rescaled to this vehicle's signature, added to r_xy
  thrust:<k>         model thrust curve off by factor k (motor/prop mismatch, or battery sag: thrust ~ V^2)
  inertia:<k>        model inertia off by factor k
  delay:<D>          actuator delay mismatch (model FD_DELAY = D samples instead of the shipped 4)
  gyro_noise:<s>     white gyro noise s [rad/s] through PX4's 30 Hz derivative filter
  gyro_bias:<b>      constant gyro bias b [rad/s] on all axes
For each: detection rate, mean / worst latency, isolation, root cause, false alarms per healthy minute.
Then: the threshold that real noise would force (no false alarm on the real-noise healthy data) and what it costs.

  .venv/bin/python simreal/robustness.py
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "task2"))
sys.path.insert(0, HERE)
import analyze as A  # noqa: E402
import fdi_replay as R  # noqa: E402
import real_vs_sim as RS  # noqa: E402

TUNED = {}   # the shipped settings, read from each log's parameters
_orig_residual = R.residual


def real_noise_series(code):
    """Normalised healthy residual (NSR vector, 2-D) of a real flight, with its own sample times."""
    import glob
    f = [p for p in glob.glob(os.path.join(HERE, "real_logs", "*.ulg")) if os.path.basename(p).startswith(code)][0]
    fl = RS.load(f)
    r = RS.residual(fl)
    # recompute the 2-D residual vector (residual() returns only its norm)
    t, U, B = fl["t"], fl["U"], fl["B"]
    dt = np.clip(np.diff(t, prepend=t[0]), 1e-4, 0.02)
    Uh, x = np.zeros_like(U), U[0].copy()
    for k in range(len(t)):
        x += dt[k] / (r["tau"] + dt[k]) * (U[k] - x)
        Uh[k] = x
    M = np.roll(Uh, r["D"], axis=0) @ B.T
    e = np.zeros((len(t), 2))
    for j in range(2):
        A_ = np.column_stack([M[fl["ok"], j], np.ones(fl["ok"].sum())])
        c, *_ = np.linalg.lstsq(A_, fl["wdot"][fl["ok"], j], rcond=None)
        e[:, j] = fl["wdot"][:, j] - c[0] * M[:, j] - c[1]
    ok = fl["ok"]
    return t[ok] - t[ok][0], e[ok] / r["sig"]


def make_residual(kind, level, noise=None):
    def residual(fl, P):
        P = dict(P)
        f_saved, w_saved, wd_saved = fl.f_cmd, fl.w, fl.wdot
        try:
            if kind == "thrust":
                fl.f_cmd = fl.f_cmd * level
            elif kind == "inertia":
                for k in ("FD_IXX", "FD_IYY", "FD_IZZ"):
                    P[k] = P[k] * level
            elif kind == "delay":
                P["FD_DELAY"] = level
            elif kind == "gyro_bias":
                fl.w = fl.w + level
            elif kind == "gyro_noise":
                rng = np.random.default_rng(0)
                n = rng.normal(0, level, fl.w.shape)
                dt = np.clip(np.diff(fl.t, prepend=fl.t[0] - 0.004), 1e-4, 0.02)
                raw = np.diff(n, axis=0, prepend=n[:1]) / dt[:, None]
                al = dt / (dt + 1 / (2 * np.pi * 30.0))
                y, out = np.zeros(3), np.zeros_like(raw)
                for k in range(len(raw)):
                    y += al[k] * (raw[k] - y)
                    out[k] = y
                fl.w, fl.wdot = fl.w + n, fl.wdot + out
            r, stat, fh = _orig_residual(fl, P)
        finally:
            fl.f_cmd, fl.w, fl.wdot = f_saved, w_saved, wd_saved
        if kind == "real_noise":
            tn, en = noise
            sig = (P["FD_KF"] * 0 + 1) * signature(fl, fh)
            tt = (fl.t - fl.t[0]) % tn[-1]
            add = np.column_stack([np.interp(tt, tn, en[:, j]) for j in range(2)]) * sig * level
            r = r.copy()
            r[:, :2] += add
            stat = np.hypot(r[:, 0], r[:, 1])
        return r, stat, fh
    return residual


def signature(fl, f_hat):
    """Total-loss signature at hover for this flight: mean hover thrust x |b_xy| (N m)."""
    f_h = np.median(f_hat[~fl.landed].mean(axis=1)) if (~fl.landed).any() else 5.0
    return f_h * np.hypot(fl.B[0, 0], fl.B[1, 0])


def f3(x):
    return "n/a" if x is None else f"{x:.3f}"


def run(runs, kind, level, overrides=None, noise=None):
    R.residual = make_residual(kind, level, noise)
    try:
        rows, fa, hs = A.score(runs, dict(TUNED, **(overrides or {})))
    finally:
        R.residual = _orig_residual
    S = A.summarize(rows, fa, hs)
    return dict(kind=kind, level=level, overrides=overrides or {}, det=S["detection_rate"], lat=S["latency_mean_ms"],
                worst=S["latency_worst_ms"], iso=S["isolation_accuracy"], rc=S["root_cause_accuracy_rpm"],
                fa=S["false_alarms"], fa_min=S["false_alarms_per_min"],
                det_by_fault={k: v["detection_rate"] for k, v in S["by_fault"].items()})


def main():
    runs = A.load_campaign("campaign")
    noises = {c: real_noise_series(c) for c in ("d708485d", "72b9c2e1")}
    cases = [("none", 0), ("thrust", 0.85), ("thrust", 1.15), ("inertia", 0.8), ("inertia", 1.2), ("delay", 0),
             ("delay", 8), ("gyro_bias", 0.05), ("gyro_noise", 0.003), ("gyro_noise", 0.01),
             ("real_noise", "d708485d"), ("real_noise", "72b9c2e1")]
    out = []
    for kind, level in cases:
        if kind == "real_noise":
            res = run(runs, kind, 1.0, noise=noises[level])
            res["level"] = level
        else:
            res = run(runs, kind, level)
        out.append(res)
        print(f"{kind:11s} {str(level):9s}: det {res['det']:.3f} lat {res['lat']:.1f} worst {res['worst']:.0f} "
              f"iso {f3(res['iso'])} rc {f3(res['rc'])} FA {res['fa']} ({res['fa_min']:.2f}/min) by fault {res['det_by_fault']}",
              flush=True)
    # threshold forced by real noise: raise FD_THR until no false alarm, see what it costs
    for code in noises:
        for thr in (0.5, 0.8, 1.2):
            res = run(runs, "real_noise", 1.0, overrides=dict(FD_THR=thr), noise=noises[code])
            res["level"] = f"{code} FD_THR={thr}"
            out.append(res)
            print(f"real_noise {code} FD_THR {thr}: det {res['det']:.3f} lat {res['lat']:.1f} worst {res['worst']:.0f} "
                  f"iso {f3(res['iso'])} FA {res['fa']} ({res['fa_min']:.2f}/min) by fault {res['det_by_fault']}", flush=True)
    json.dump(out, open(os.path.join(HERE, "robustness.json"), "w"), indent=1, default=float)

    lab = [f"{o['kind']}\n{o['level']}" for o in out]
    fig, ax = plt.subplots(3, 1, figsize=(13, 10), sharex=True)
    x = np.arange(len(out))
    ax[0].bar(x, [o["det"] * 100 for o in out], color="C0")
    ax[0].set_ylabel("detection rate [%]")
    ax[1].bar(x, [o["fa_min"] for o in out], color="C3")
    ax[1].set_ylabel("false alarms / healthy min")
    ax[1].set_yscale("symlog", linthresh=0.1)
    ax[2].bar(x, [o["lat"] for o in out], color="C2", label="mean")
    ax[2].plot(x, [o["worst"] for o in out], "k_", ms=14, label="worst")
    ax[2].set_ylabel("latency [ms]")
    ax[2].legend(fontsize=8)
    ax[2].set_xticks(x, lab, rotation=60, fontsize=7, ha="right")
    for a in ax:
        a.grid(alpha=0.3, axis="y")
    fig.suptitle("Shipped detector replayed on the 80 Task 2 campaign flights with one real-world effect at a time")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "robustness.png"), dpi=110)
    print("plot: simreal/robustness.png")


if __name__ == "__main__":
    main()
