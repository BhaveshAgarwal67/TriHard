#!/usr/bin/env python3
"""Step 0 MuJoCo check: Skydio X2 hovering under a cascaded PD controller, rotor 1 cut mid-flight.

Same result as PX4 SITL: a 4-rotor controller that keeps commanding yaw cannot survive the loss.
  .venv/bin/python setup/mujoco_smoke.py            # writes setup/results/mujoco_smoke*.png
  .venv/bin/python setup/mujoco_smoke.py --viewer   # interactive MuJoCo viewer
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import mujoco.viewer
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "..", "models", "skydio_x2", "scene.xml")
OUT = os.path.join(HERE, "results")


def quat_to_euler(q):
    w, x, y, z = q
    return np.array([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                     np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                     np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


class Controller:
    """Position PD -> desired tilt -> attitude PD -> [T, tau] -> rotor thrusts via inverse allocation."""

    def __init__(self, m):
        body = m.body("x2").id
        self.mass = m.body_subtreemass[body]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, m.body_iquat[body])     # body_inertia is in the principal frame
        R = R.reshape(3, 3)
        self.J = R @ np.diag(m.body_inertia[body]) @ R.T
        self.g = -m.opt.gravity[2]
        # allocation: [T, tau_x, tau_y, tau_z]^T = B f, from thrust site positions and yaw gear
        cols = []
        for i in range(m.nu):
            px, py, _ = m.site_pos[m.actuator_trnid[i, 0]]
            k = m.actuator_gear[i, 5]
            cols.append([1.0, py, -px, k])
        self.B = np.array(cols).T
        self.Binv = np.linalg.inv(self.B)
        self.fmax = m.actuator_ctrlrange[0, 1]

    def __call__(self, d, p_ref, yaw_ref=0.0):
        p, v = d.qpos[:3], d.qvel[:3]
        eul, w = quat_to_euler(d.qpos[3:7]), d.qvel[3:6]  # free-joint angular velocity is in body frame
        a = 1.5 * (p_ref - p) - 2.0 * v                   # desired acceleration (world)
        T = self.mass * (self.g + a[2]) / max(np.cos(eul[0]) * np.cos(eul[1]), 0.3)
        cy, sy = np.cos(eul[2]), np.sin(eul[2])
        roll_ref = np.clip((a[0] * sy - a[1] * cy) / self.g, -0.4, 0.4)
        pitch_ref = np.clip((a[0] * cy + a[1] * sy) / self.g, -0.4, 0.4)
        e = np.array([roll_ref, pitch_ref, yaw_ref]) - eul
        e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
        tau = self.J @ (np.array([60.0, 60.0, 10.0]) * e - np.array([12.0, 12.0, 5.0]) * w)
        return np.clip(self.Binv @ np.r_[T, tau], 0, self.fmax)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fail-rotor", type=int, default=1)
    ap.add_argument("--t-fail", type=float, default=3.0)
    ap.add_argument("--t-end", type=float, default=6.0)
    ap.add_argument("--viewer", action="store_true")
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("hover").id)
    d.qpos[2] = 2.0
    ctrl = Controller(m)
    p_ref = np.array([0.0, 0.0, 2.0])
    print(f"mass {ctrl.mass:.3f} kg, dt {m.opt.timestep} s, inertia [kg m^2] =\n{np.round(ctrl.J, 5)}")

    def step():
        f = ctrl(d, p_ref)
        if d.time >= a.t_fail:
            f[a.fail_rotor - 1] = 0.0  # complete rotor stop
        d.ctrl[:] = f
        mujoco.mj_step(m, d)
        return f

    if a.viewer:
        import time
        with mujoco.viewer.launch_passive(m, d) as v:
            while v.is_running() and d.time < a.t_end:
                step()
                v.sync()
                time.sleep(m.opt.timestep)
        return

    log = {k: [] for k in ("t", "p", "eul", "w", "f")}
    while d.time < a.t_end:
        f = step()
        log["t"].append(d.time); log["p"].append(d.qpos[:3].copy())
        log["eul"].append(np.degrees(quat_to_euler(d.qpos[3:7]))); log["w"].append(d.qvel[3:6].copy())
        log["f"].append(f.copy())
    L = {k: np.array(v) for k, v in log.items()}

    os.makedirs(OUT, exist_ok=True)
    fig, ax = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    for i, n in enumerate("xyz"):
        ax[0].plot(L["t"], L["p"][:, i], label=n)
    ax[0].set_ylabel("position [m]")
    for i, n in enumerate(("roll", "pitch", "yaw")):
        ax[1].plot(L["t"], L["eul"][:, i], label=n)
    ax[1].set_ylabel("attitude [deg]")
    for i, n in enumerate("pqr"):
        ax[2].plot(L["t"], L["w"][:, i], label=n)
    ax[2].set_ylabel("body rate [rad/s]")
    for i in range(4):
        ax[3].plot(L["t"], L["f"][:, i], label=f"rotor {i + 1}")
    ax[3].set_ylabel("rotor thrust [N]")
    ax[3].set_xlabel("time [s]")
    for x in ax:
        x.axvline(a.t_fail, color="r", ls="--", lw=1)
        x.grid(alpha=0.3)
        x.legend(loc="upper left", fontsize=8)
    fig.suptitle(f"MuJoCo Skydio X2, 4-rotor PD controller, rotor {a.fail_rotor} cut at t={a.t_fail} s (red)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "mujoco_smoke.png"), dpi=110)

    try:  # offscreen render of the final state (needs EGL or OSMesa; skipped if unavailable)
        with mujoco.Renderer(m, 480, 640) as r:
            r.update_scene(d, camera="track")
            plt.imsave(os.path.join(OUT, "mujoco_smoke_frame.png"), r.render())
    except Exception as e:
        print("render skipped:", e)

    after = L["t"] >= a.t_fail
    tilt = np.degrees(np.arccos(np.clip(np.cos(np.radians(L["eul"][:, 0])) * np.cos(np.radians(L["eul"][:, 1])), -1, 1)))
    print(f"before failure: alt {L['p'][~after, 2].min():.2f}..{L['p'][~after, 2].max():.2f} m")
    print(f"after failure : min alt {L['p'][after, 2].min():.2f} m, max tilt {tilt[after].max():.0f} deg, "
          f"max |r| {np.abs(L['w'][after, 2]).max():.1f} rad/s")
    print("plots in", OUT)


if __name__ == "__main__":
    main()
