#!/usr/bin/env python3
"""Identify the detector's rigid-body model from healthy flight data (Task 2b, model parameters).

The module's default model came from PX4's x500 airframe file (CA_ROTORi_PX/PY/KM) and a hand-computed inertia.  Those
are the control allocator's numbers, not the vehicle's: the allocator only needs the right *signs and ratios*, the
residual needs the actual torques.  Here every torque term is fitted by least squares on healthy flight, per axis:

    J_aa w_dot_a  =  sum_i b_ai LPF(f_hat_i)  -  c_a LPF((w x Jw)_a / c_a)  -  D_a LPF(w_a)  +  e_a     (a = x, y, z)

  w_dot          PX4's filtered gyro derivative (what the module uses)
  f_hat_i        rotor thrust through the module's actuator model (FD_DELAY, FD_TAU_MOT/FD_TAU_DN)
  LPF            the module's matched filter (IMU_DGYRO_CUTOFF), FD_MATCH = 1
  b_ai           rotor torque arms: x: -py_i, y: px_i, z: km_i            (symmetric fit: +-ly, +-lx, +-km)
  D_a            rate damping (rotor drag / blade flapping: a rotating vehicle sees an in-plane airflow at each rotor)
  e_a            constant (centre-of-mass offset, rotor misalignment)

Samples with a saturated command (any rotor at 0 or 1) or near ground are excluded: there the actuator, not the body,
is the unknown.  The fit is linear in (J_aa, b_a, D_a, e_a, gyroscopic coefficient) because LPF is linear.

Also fits the rotor-drag coefficient FD_DRAG (drag_fit).

  .venv/bin/python task2/identify.py task2/logs/campaign/healthy.ulg task2/logs/random_test/healthy_random_777.ulg
"""
import argparse
import json

import numpy as np

import fdi_replay as R


def lpf(x, dt, cutoff):
    tf = 1.0 / (2 * np.pi * max(cutoff, 1.0))
    al = dt / (tf + dt)
    y = np.empty_like(x)
    s = x[0].copy()
    for k in range(len(x)):
        s = s + al[k] * (x[k] - s)
        y[k] = s
    return y


# rotor sign pattern of the x500 (PX4 order): x arm -py sign, y arm px sign, yaw km sign
SX = np.array([-1, 1, 1, -1])   # -sign(py)
SY = np.array([1, -1, 1, -1])   # sign(px)
SZ = np.array([1, 1, -1, -1])   # sign(km)


def regressors(fl, P):
    """Filtered regressors and targets for the three axes, and the fit mask."""
    _, _, f_hat = R.residual(fl, P)
    dt = np.clip(np.diff(fl.t, prepend=fl.t[0] - 0.004), 1e-4, 0.02)
    cut = P["IMU_DGYRO_CUTOFF"]
    w = fl.w
    F = lpf(f_hat, dt, cut) if P["FD_MATCH"] else f_hat
    W = lpf(w, dt, cut) if P["FD_MATCH"] else w
    g = np.column_stack([w[:, 1] * w[:, 2], w[:, 0] * w[:, 2], w[:, 0] * w[:, 1]])
    G = lpf(g, dt, cut) if P["FD_MATCH"] else g
    u = (fl.f_cmd / P["FD_KF"]) ** 0.5
    sat = (u >= P["FD_WMAX"] - 1) | (u <= P["FD_WMIN"] + 1)
    sat_any = np.convolve(sat.any(1).astype(float), np.ones(50), "same") > 0   # +-0.1 s around saturation
    air = ~fl.landed
    t_air = np.where(air, fl.t, np.nan)
    since = np.zeros(len(fl.t))
    t0 = None
    for k in range(len(fl.t)):
        if not air[k]:
            t0 = None
        elif t0 is None:
            t0 = fl.t[k]
        since[k] = fl.t[k] - t0 if t0 is not None else -1
    mask = (since > 3.0) & ~sat_any & ~fl.upset
    return dict(F=F, W=W, G=G, wdot=fl.wdot, mask=mask)


def fit(rg, sym=True):
    fit.r2 = {}
    """Least squares per axis.  Returns dict of parameters."""
    m = rg["mask"]
    F, W, G, wd = rg["F"][m], rg["W"][m], rg["G"][m], rg["wdot"][m]
    out = {}
    one = np.ones(len(wd))
    for a, S in enumerate((SX, SY, SZ)):
        # unknowns: arm (or 4 arms), gyroscopic coefficient (J_cc - J_bb etc.), damping, constant;  J_aa moved to the
        # left by dividing: we fit  w_dot_a = (1/J_aa) [ ... ]  ->  regress w_dot_a on the torque regressors
        arm = (F @ S)[:, None] if sym else F * S
        A = np.column_stack([arm, -G[:, a], -W[:, a], one])
        th, *_ = np.linalg.lstsq(A, wd[:, a], rcond=None)
        out[a] = th
        fit.r2[a] = float(1 - np.var(wd[:, a] - A @ th) / np.var(wd[:, a]))
    return out


def to_params(th, J_ref):
    """Convert the per-axis fits (which are divided by J_aa) to module parameters, fixing J_aa from the gyroscopic
    terms is ill-conditioned, so J_aa stays at J_ref and the arms/km/damping are scaled by it."""
    Jx, Jy, Jz = J_ref
    ly, lx, km = th[0][0] * Jx, th[1][0] * Jy, th[2][0] * Jz
    return dict(ly=ly, lx=lx, km_over_l=km, Dx=th[0][-2] * Jx, Dy=th[1][-2] * Jy, Dz=th[2][-2] * Jz,
                ex=th[0][-1] * Jx, ey=th[1][-1] * Jy, ez=th[2][-1] * Jz)


def drag_fit(fl, mask):
    """Rotor-drag coefficient FD_DRAG by least squares.  The residual is linear in FD_DRAG (the matched filter is
    linear), so r(c) = r(0) - c G with G = (r(0) - r(1e-6)) / 1e-6; fit c on the roll/pitch residual."""
    P0 = dict(fl.params, FD_DRAG=0.0)
    r0, _, _ = R.residual(fl, P0)
    r1, _, _ = R.residual(fl, dict(P0, FD_DRAG=1e-6))
    G = (r0 - r1) / 1e-6
    y, X = r0[mask, :2].ravel(), G[mask, :2].ravel()
    c = float(X @ y / (X @ X))
    fast = mask & (np.hypot(fl.v_body[:, 0], fl.v_body[:, 1]) > 6.0)
    return dict(c=c, var_explained=float(1 - np.var(y - c * X) / np.var(y)),
                bias_fast_Nm=float(np.median(np.hypot(*r0[fast, :2].T))) if fast.any() else None,
                bias_fast_after_Nm=float(np.median(np.hypot(*(r0[fast, :2] - c * G[fast, :2]).T))) if fast.any() else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("train", nargs="+")
    ap.add_argument("--test", nargs="*", default=[])
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    rgs = []
    for p in a.train:
        fl = R.load(p)
        rgs.append(regressors(fl, fl.params))
    rg = {k: np.concatenate([r[k] for r in rgs]) for k in rgs[0]}
    P = fl.params
    J = (P["FD_IXX"], P["FD_IYY"], P["FD_IZZ"])
    th = fit(rg)
    prm = to_params(th, J)
    print("samples", int(rg["mask"].sum()))
    print("identified:", {k: round(v, 5) for k, v in prm.items()})
    print("R^2 per axis (x, y, z):", [round(fit.r2[a], 3) for a in range(3)], "(x, y: closed-loop data, not usable)")
    print("airframe  :", dict(ly=0.21, lx=0.13, km=0.05))
    for p, r in zip(a.train, rgs):
        fl = R.load(p)
        d = drag_fit(fl, r["mask"])
        print(f"drag fit {p}: FD_DRAG = {d['c']:.3g} (physical h*c_d = 4.68e-06), roll/pitch residual variance explained "
              f"{100 * d['var_explained']:.0f} %, median |r_xy| above 6 m/s {d['bias_fast_Nm']} -> {d['bias_fast_after_Nm']} N m")
    if a.out:
        json.dump(prm, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
