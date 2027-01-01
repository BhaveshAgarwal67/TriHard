#!/usr/bin/env python3
"""Track B: size a quadrotor that can hover on three motors (relaxed hover), from a manufacturer thrust table.

  .venv/bin/python trackB/sizing.py          # prints every number used in trackB/README.md, writes trackB/*.png

Design: Holybro X500 V2 frame (500 mm wheelbase) + T-Motor AIR2216II KV920 / T1045 props on 4S + AM32 4-in-1 ESC with
RPM telemetry + Pixhawk 6C.  The relaxed-hover equilibrium is solved with task1/equilibrium.py (same maths as Task 1b).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "task1"))
from equilibrium import solve  # noqa: E402
from model import QuadParams  # noqa: E402

G = 9.81
# T-Motor AIR2216II KV920 + T1045, 16 V bench test (ligpower.com Air Gear 450II page): throttle, thrust g, current A, RPM
TABLE = np.array([
    [30, 210, 1.44, 4042], [35, 259, 1.87, 4469], [40, 309, 2.29, 4855], [45, 373, 2.86, 5301], [50, 447, 3.60, 5780],
    [55, 536, 4.53, 6298], [60, 628, 5.61, 6800], [65, 729, 6.78, 7281], [70, 814, 7.92, 7679], [75, 906, 9.20, 8096],
    [80, 993, 10.59, 8468], [85, 1087, 12.11, 8867], [90, 1191, 13.81, 9257], [95, 1289, 15.68, 9675],
    [100, 1332, 16.37, 9857]])
SAG = 14.8 / 16.0          # loaded 4S pack sits near 3.7 V/cell, not 4.0 V/cell: thrust at full throttle ~ V^2
F_MAX_G = min(1332 * SAG**2, 1200)   # also the prop's rated thrust limit (1.2 kg)

# mass budget [g] (manufacturer figures where available, the rest estimated and marked)
MASS = [
    ("Frame: Holybro X500 V2 (plates, arms, landing gear, rails)", 610, "Holybro spec"),
    ("Motors 4 x AIR2216II KV920 (with cable)", 4 * 64, "T-Motor"),
    ("Propellers 4 x T1045", 4 * 13, "T-Motor"),
    ("ESC: 4-in-1 50 A AM32 (RPM telemetry), 30x30", 15, "estimate"),
    ("Flight controller Pixhawk 6C (plastic case)", 35, "estimate"),
    ("GPS Holybro M10 + mast", 50, "estimate"),
    ("Power module PM02 + wiring, XT60, straps", 80, "estimate"),
    ("Telemetry SiK V3 + ELRS receiver", 40, "estimate"),
    ("Battery Tattu 4S 5200 mAh 35C", 437, "listing"),
]


_last = {}


def eq(p, rho):
    """solve() with continuation: start from the nearest solution found so far when the default guess fails."""
    key = (p.gamma, rho)
    try:
        e = solve(p, rho, failed=0)
    except RuntimeError:
        e = None
        for (g0, r0), x in sorted(_last.items(), key=lambda kv: abs(kv[0][0] - p.gamma) + abs(kv[0][1] - rho)):
            try:
                e = solve(p, rho, failed=0, guess=x)
                break
            except RuntimeError:
                continue
        if e is None:
            raise
    _last[key] = np.r_[max(e["f"]), e["w"]]
    return e


def thrust_to(col, grams):
    """Interpolate a table column at a given thrust per motor (grams)."""
    return np.interp(grams, TABLE[:, 1], TABLE[:, col])


def inertia(m_total, m_motor, arm_xy, box=(0.16, 0.16, 0.10)):
    """Motors as point masses at (+-arm_xy, +-arm_xy, 0); everything else a uniform box at the CoM."""
    mb = m_total - 4 * m_motor
    a, b, c = box
    Jb = mb / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
    Jm = 4 * m_motor * np.diag([arm_xy**2, arm_xy**2, 2 * arm_xy**2])
    return Jb + Jm


def main():
    m_g = sum(w for _, w, _ in MASS)
    m = m_g / 1000
    W = m * G
    f_max = F_MAX_G / 1000 * G
    print("== Mass budget ==")
    for n, w, src in MASS:
        print(f"  {w:5.0f} g  {n}  [{src}]")
    print(f"  total {m_g:.0f} g  -> weight {W:.2f} N")
    print(f"\n== Thrust ==  f_max per motor {F_MAX_G:.0f} g = {f_max:.2f} N (16 V table x sag {SAG:.3f}^2, capped by 1.2 kg prop rating)")
    print(f"  total T/W = {4 * f_max / W:.2f}   (target 2.5-3; normal drones ~2)")

    # geometry: 500 mm wheelbase -> motor at 0.25 m from centre, (x, y) = +-0.177 m (X layout)
    arm = 0.25
    xy = arm / np.sqrt(2)
    m_motor = (64 + 13 + 5) / 1000            # motor + prop + mount/screws
    J = inertia(m, m_motor, xy)
    print(f"\n== Geometry / inertia ==  arm {arm} m, rotors at (+-{xy:.3f}, +-{xy:.3f}) m")
    print(f"  J = diag({J[0, 0]:.4f}, {J[1, 1]:.4f}, {J[2, 2]:.4f}) kg m^2  (motors as point masses, rest as a 16x16x10 cm box)")

    # yaw torque coefficient from the table: shaft power P_mech ~ 0.8 P_elec = tau w  ->  kappa = tau / f
    k50 = (0.8 * 16 * 3.60) / (5780 * 2 * np.pi / 60) / (447 / 1000 * G)
    print(f"  kappa (reaction torque / thrust) from the 50 % row: {k50:.4f} m (Gazebo x500 uses 0.016)")

    r = np.array([[xy, -xy], [-xy, xy], [xy, xy], [-xy, -xy]])      # PX4 x500 order: FR, RL, FL, RR (FLU)
    kap = 0.017 * np.array([-1.0, -1.0, 1.0, 1.0])

    print("\n== Relaxed hover (motor 1 = front-right failed) ==")
    print("  gamma = yaw drag coefficient tau_z = -gamma r, not on any datasheet: Gazebo identification gave 0.0125 for")
    print("  this size; swept 0.006-0.02.  rho = f_opposite / f_adjacent.")
    rows = []
    for gamma in (0.02, 0.0125, 0.009, 0.006):
        for rho in (0.5, 0.4, 0.3):
            p = QuadParams(m=m, J=J, r=r, kappa=kap, f_max=f_max, gamma=gamma)
            e = eq(p, rho)
            f = e["f"]
            fa = max(f)
            g_adj = fa / G * 1000
            rows.append((gamma, rho, f, e["w"][2], e["tilt_deg"], fa / f_max))
            print(f"  gamma {gamma:.4f} rho {rho:.1f}: f = {np.round(f, 2)} N  spin r = {abs(e['w'][2]):5.1f} rad/s "
                  f"({np.degrees(abs(e['w'][2])):5.0f} deg/s)  tilt {e['tilt_deg']:4.1f} deg  "
                  f"loaded motors at {fa / f_max:4.0%} of f_max = {g_adj:.0f} g -> {thrust_to(0, g_adj):.0f} % throttle, "
                  f"{thrust_to(2, g_adj):.1f} A")

    # design point
    gamma, rho = 0.0125, 0.4
    p = QuadParams(m=m, J=J, r=r, kappa=kap, f_max=f_max, gamma=gamma)
    e = eq(p, rho)
    f = e["f"]
    loaded_g = max(f) / G * 1000
    opp_g = sorted(f)[1] / G * 1000
    I_loaded = thrust_to(2, loaded_g)
    I_opp = thrust_to(2, opp_g)
    I_avionics = 0.6
    I3 = 2 * I_loaded + I_opp + I_avionics
    hover4_g = m_g / 4
    I4 = 4 * thrust_to(2, hover4_g) + I_avionics
    cap_ah, usable = 5.2, 0.8
    print(f"\n== Design point gamma {gamma}, rho {rho} ==")
    print(f"  loaded motors {loaded_g:.0f} g each ({loaded_g / F_MAX_G:.0%} of f_max: {1 - loaded_g / F_MAX_G:.0%} left for control), "
          f"opposite motor {opp_g:.0f} g")
    print(f"  spin {abs(e['w'][2]):.1f} rad/s = {np.degrees(abs(e['w'][2])):.0f} deg/s vs gyro range 2000 deg/s (34.9 rad/s): "
          f"{abs(e['w'][2]) / np.radians(2000):.0%} of range")
    print(f"  current: 2 x {I_loaded:.1f} A + {I_opp:.1f} A + {I_avionics} A avionics = {I3:.1f} A")
    print(f"  ESC: worst case full throttle {TABLE[-1, 2]:.1f} A per motor at 16 V -> rating >= 1.5 x = {1.5 * TABLE[-1, 2]:.0f} A "
          f"(50 A 4-in-1 gives 3x margin; the 20 A ESCs of the ARF kit give only 1.2x)")
    print(f"  flight time on 3 motors: {cap_ah} Ah x {usable:.0%} usable / {I3:.1f} A = {cap_ah * usable / I3 * 60:.1f} min")
    print(f"  (healthy 4-motor hover: {hover4_g:.0f} g per motor, {I4:.1f} A -> {cap_ah * usable / I4 * 60:.1f} min; "
          f"Holybro quotes ~18 min for the X500 V2 on 5000 mAh)")
    print(f"  battery C-rate on 3 motors: {I3 / cap_ah:.1f}C (pack is 35C)")

    # arm length trade-off: frame mass grows ~ linearly with arm (carbon tube + wiring ~ 0.25 g/mm per arm, estimate)
    print("\n== Arm length trade-off (rho 0.4; gamma = 0.0125 at 0.25 m, scaled with arm^2) ==")
    for arm_l in (0.18, 0.22, 0.25, 0.30, 0.35):
        xy_l = arm_l / np.sqrt(2)
        m_l = m + 4 * 0.25 * (arm_l - 0.25) * 1000 / 1000        # 0.25 g per mm per arm -> kg
        J_l = inertia(m_l, m_motor, xy_l)
        gamma_l = gamma * (arm_l / 0.25) ** 2     # rotor-drag yaw damping gamma = c_d r^2 sum|w| (task1/model.py) grows with arm^2
        p_l = QuadParams(m=m_l, J=J_l, r=np.array([[xy_l, -xy_l], [-xy_l, xy_l], [xy_l, xy_l], [-xy_l, -xy_l]]),
                         kappa=kap, f_max=f_max, gamma=gamma_l)
        e_l = eq(p_l, rho)
        prop_ok = 2 * xy_l > 0.254 + 0.03          # 10" props need > 254 mm + clearance between adjacent motors
        tau_max = (f_max - max(e_l["f"])) * xy_l   # spare roll/pitch torque from one loaded motor
        print(f"  arm {arm_l:.2f} m: m {m_l:.3f} kg  gamma {gamma_l:.4f}  Jzz {J_l[2, 2]:.4f}  tilt {e_l['tilt_deg']:4.1f} deg  "
              f"spin {abs(e_l['w'][2]):4.1f} rad/s  spare torque {tau_max:.2f} N m  10-inch props fit: {prop_ok}")

    # plots: motor use and spin rate vs rho for the gamma sweep
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    rhos = np.linspace(0.7, 0.15, 23)
    for gamma in (0.02, 0.0125, 0.009, 0.006):
        p = QuadParams(m=m, J=J, r=r, kappa=kap, f_max=f_max, gamma=gamma)
        use, spin = [], []
        for rh in rhos:
            e = eq(p, rh)
            use.append(max(e["f"]) / f_max)
            spin.append(abs(e["w"][2]))
        ax[0].plot(rhos, np.array(use) * 100, label=f"gamma {gamma}")
        ax[1].plot(rhos, spin, label=f"gamma {gamma}")
    ax[0].axhline(70, color="r", ls="--", lw=1, label="70 % (30 % control margin)")
    ax[0].set_xlabel("rho = f_opposite / f_adjacent")
    ax[0].set_ylabel("loaded motor thrust [% of f_max]")
    ax[0].set_title(f"Motor use at relaxed hover (m = {m:.2f} kg, f_max = {F_MAX_G:.0f} g)")
    ax[1].axhline(np.radians(2000), color="r", ls="--", lw=1, label="gyro limit 2000 deg/s")
    ax[1].set_xlabel("rho = f_opposite / f_adjacent")
    ax[1].set_ylabel("spin rate r [rad/s]")
    ax[1].set_title("Spin rate at relaxed hover")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "relaxed_hover_sizing.png"), dpi=110)

    fig, ax = plt.subplots(figsize=(7, 4.2))
    ax.plot(TABLE[:, 1], TABLE[:, 2], "o-", label="current [A]")
    ax2 = ax.twinx()
    ax2.plot(TABLE[:, 1], TABLE[:, 0], "s-", color="C1", label="throttle [%]")
    for gx, lab in ((hover4_g, "4-motor hover"), (loaded_g, "3-motor, loaded pair"), (opp_g, "3-motor, opposite")):
        ax.axvline(gx, color="k", ls=":", lw=1)
        ax.text(gx, ax.get_ylim()[1] * 0.92, lab, rotation=90, ha="right", va="top", fontsize=8)
    ax.set_xlabel("thrust per motor [g]  (T-Motor AIR2216II KV920 + T1045, 16 V)")
    ax.set_ylabel("current per motor [A]")
    ax2.set_ylabel("throttle [%]")
    ax.set_title("Manufacturer thrust table with the operating points")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "thrust_table_operating_points.png"), dpi=110)
    print("\nplots: trackB/relaxed_hover_sizing.png, trackB/thrust_table_operating_points.png")


if __name__ == "__main__":
    main()
