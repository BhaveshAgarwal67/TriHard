#!/usr/bin/env python3
"""Relaxed-hover equilibrium with one rotor failed (Mueller & D'Andrea, ICRA 2014), solved for our X2 model.

Equilibrium = body spins at a constant body-frame rate w_bar about a body-fixed "primary axis"
n_bar = w_bar/|w_bar| that points straight up in the world.  Conditions:
  (1)  w x J w = tau(f, w)               (Euler, w_dot = 0)
  (2)  (sum f) * n_z = m g               (thrust averaged over one revolution balances weight)
Unknowns f_adj (the two rotors next to the failed one, kept equal), f_opp = rho * f_adj, and w = (p, q, r):
4 equations, 4 unknowns for each chosen thrust ratio rho.

  .venv/bin/python task1/equilibrium.py        # prints the table and writes task1/results/equilibrium.png
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import fsolve

from model import body_torque, load_params

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")


def rotor_roles(failed, r=None):
    """Indices (adjacent_a, opposite, adjacent_b) of the live rotors.  With rotor positions r (4x2) the
    opposite rotor is found geometrically (PX4 numbers the x500 rotors 0 FR, 1 RL, 2 FL, 3 RR - not a ring);
    without r the rotors are assumed to be laid out in a ring (MuJoCo X2)."""
    if r is None:
        return (failed + 1) % 4, (failed + 2) % 4, (failed + 3) % 4
    o = int(np.argmin([np.linalg.norm(r[j] + r[failed]) if j != failed else np.inf for j in range(4)]))
    a1, a2 = [j for j in range(4) if j not in (failed, o)]
    return a1, o, a2


def thrusts(f_adj, rho, failed, r=None):
    a1, o, a2 = rotor_roles(failed, r)
    f = np.zeros(4)
    f[a1] = f[a2] = f_adj
    f[o] = rho * f_adj
    return f


def solve(p, rho, failed=0, guess=None):
    """Return dict with f (4), w_bar (3), n_bar (3, body frame) for thrust ratio rho = f_opp / f_adj."""
    a1, o, _ = rotor_roles(failed, p.r)
    kz = p.kappa[a1] * (2 - rho)  # net reaction torque coefficient (adjacent pair dominates)

    def residual(x):
        f_adj, w = x[0], x[1:]
        f = thrusts(f_adj, rho, failed, p.r)
        n_z = abs(w[2]) / np.linalg.norm(w)
        return np.r_[np.cross(w, p.J @ w) - body_torque(p, f, w), f.sum() * n_z - p.m * p.g]

    if guess is None:  # closed-form small-tilt approximation (see report, eq. for r_bar, p_bar, q_bar)
        f0 = p.m * p.g / (2 + rho)
        r0 = kz * f0 / p.gamma
        tau_xy = p.B[1:3] @ thrusts(f0, rho, failed, p.r)
        q0 = tau_xy[0] / (r0 * (p.J[2, 2] - p.J[1, 1]))
        p0 = -tau_xy[1] / (r0 * (p.J[2, 2] - p.J[0, 0]))
        guess = np.r_[f0, p0, q0, r0]
    x, info, ier, msg = fsolve(residual, guess, full_output=True, xtol=1e-12)
    if ier != 1:
        raise RuntimeError(msg)
    w = x[1:]
    n = np.sign(w[2]) * w / np.linalg.norm(w)
    return dict(rho=rho, f=thrusts(x[0], rho, failed, p.r), w=w, n=n, approx=guess,
                tilt_deg=np.degrees(np.arccos(n[2])), residual=np.abs(residual(x)).max())


def main():
    p = load_params()
    os.makedirs(OUT, exist_ok=True)
    print(f"m={p.m} kg, gamma={p.gamma} N m s, kappa={abs(p.kappa[0])} m, failed rotor = 1\n")
    print(" rho | f_adj  f_opp [N] |  p      q      r  [rad/s] | |w| [rad/s] [deg/s] | tilt(n,z_B) | approx r")
    for rho in (0.0, 0.25, 0.5, 0.75, 1.0):
        e = solve(p, rho)
        a1, o, _ = rotor_roles(0)
        wn = np.linalg.norm(e["w"])
        print(f"{rho:4.2f} | {e['f'][a1]:5.2f}  {e['f'][o]:5.2f}     | {e['w'][0]:6.2f} {e['w'][1]:6.2f} {e['w'][2]:6.2f}"
              f"       | {wn:6.2f}  {np.degrees(wn):7.0f}      | {e['tilt_deg']:5.2f} deg   | {e['approx'][3]:6.2f}")

    # sweep rho and gamma
    rhos = np.linspace(0.0, 1.0, 41)
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    for gamma in (4e-3, 7.5e-3, 1.5e-2):
        pg = load_params(gamma=gamma)
        E = [solve(pg, r) for r in rhos]
        lbl = f"$\\gamma$={gamma:g} N m s"
        ax[0].plot(rhos, [np.linalg.norm(e["w"]) for e in E], label=lbl)
        ax[1].plot(rhos, [e["tilt_deg"] for e in E], label=lbl)
    E = [solve(p, r) for r in rhos]
    ax[2].plot(rhos, [e["f"][1] for e in E], label="adjacent rotors 2, 4")
    ax[2].plot(rhos, [e["f"][2] for e in E], label="opposite rotor 3")
    ax[2].axhline(p.f_max, color="k", ls=":", label="f_max")
    ax[0].axhline(np.radians(2000), color="r", ls="--", lw=1, label="gyro limit 2000 deg/s")
    ax[0].set(xlabel="thrust ratio rho = f_opp / f_adj", ylabel="spin rate |w| [rad/s]", title="Equilibrium spin rate")
    ax[1].set(xlabel="rho", ylabel="angle between n and z_B [deg]", title="Primary-axis tilt in body")
    ax[2].set(xlabel="rho", ylabel="thrust [N]", title=f"Rotor thrusts ($\\gamma$={p.gamma:g})")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    fig.suptitle("Relaxed hover of Skydio X2 (1.325 kg) with rotor 1 failed")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "equilibrium.png"), dpi=110)
    print("\nwrote", os.path.join(OUT, "equilibrium.png"))


if __name__ == "__main__":
    main()
