#!/usr/bin/env python3
"""Watch (or record) the X2 losing a rotor and recovering under a fault-tolerant controller.

Same plant, detector and controllers as run_benchmark.py; the stock controller flies until the detector fires.

  ../.venv/bin/python watch.py                       # live MuJoCo viewer, relaxed-hover LQR, real time
  ../.venv/bin/python watch.py --speed 0.25          # slow motion (see the spin-up transient)
  ../.venv/bin/python watch.py --ctrl stock          # compare: stock controller crashes
  ../.venv/bin/python watch.py --ctrl yawfree --failed 3
  MUJOCO_GL=egl ../.venv/bin/python watch.py --record results/lqr_rotor1.mp4   # offscreen video, no window
  MUJOCO_GL=egl ../.venv/bin/python watch.py --takeoff --t-fail 10 --t-end 50 --record results/lqr_takeoff_fail_hover.mp4
      # video: take off from the ground, rotor 1 fails at 10 s, recover, spinning hover until 50 s
"""
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

from controllers import RelaxedHoverLQR, StockPD, YawFreePD
from detector import ResidualDetector
from model import load_params
from sim import QuadSim

FAULT_CTRL = {"lqr": RelaxedHoverLQR, "yawfree": YawFreePD, "stock": None}


class Flight:
    def __init__(self, ctrl, failed, t_fail, p_ref, takeoff=False):
        self.p = load_params()
        self.sim = QuadSim(self.p, gyro_noise=0.003)
        self.takeoff = takeoff
        self.p_goal = p_ref.copy()
        # takeoff: start on the ground, climb at 0.6 m/s; the detector is armed once airborne and settled
        self.sim.reset(pos=np.array([p_ref[0], p_ref[1], 0.12]) if takeoff else p_ref)
        self.t_arm = (p_ref[2] / 0.6 + 2.0) if takeoff else 0.0
        self.det = ResidualDetector(self.p, self.sim.dt)
        self.active = StockPD(self.p)
        self.ctrl, self.failed, self.t_fail, self.p_ref = ctrl, failed, t_fail, p_ref
        self.f_cmd = np.full(4, self.p.m * self.p.g / 4)
        self.switched = False

    def step(self):
        sim = self.sim
        if sim.t >= self.t_fail and sim.health[self.failed] == 1.0:
            sim.health[self.failed] = 0.0
            print(f"t={sim.t:6.2f} s  rotor {self.failed + 1} STOPPED")
        s = dict(pos=sim.pos, vel=sim.vel, R=sim.R, omega=sim.gyro())
        if self.takeoff:
            self.p_ref = self.p_goal.copy()
            self.p_ref[2] = min(self.p_goal[2], 0.12 + 0.6 * sim.t)
        if sim.t < self.t_arm:
            self.det = ResidualDetector(self.p, self.sim.dt)        # not armed yet (ground contact, climb)
        d = self.det.update(sim.t, s["omega"], self.f_cmd)
        if d is not None and not self.switched:
            self.switched = True
            print(f"t={sim.t:6.2f} s  detector: rotor {d[1] + 1} failed "
                  f"(+{(d[0] - self.t_fail) * 1e3:.0f} ms, est. loss {d[2]:.0%})")
            if FAULT_CTRL[self.ctrl] is not None:
                self.active = FAULT_CTRL[self.ctrl](self.p, d[1])
                print(f"              switched to {self.active.name}")
        self.f_cmd = self.active(s, self.p_ref)
        sim.step(self.f_cmd)

    def status(self):
        s = self.sim
        tilt = np.degrees(np.arccos(np.clip(s.R[2, 2], -1, 1)))
        return (f"t={s.t:6.2f} s  alt {s.pos[2]:5.2f} m  xy-err {np.linalg.norm(s.pos[:2] - self.p_ref[:2]):5.2f} m  "
                f"tilt {tilt:5.1f} deg  spin {np.linalg.norm(s.omega):5.1f} rad/s  "
                f"thrust [{', '.join(f'{f:4.1f}' for f in s.f * s.health)}] N")


def track_camera(cam, body, distance=1.4):
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = body
    cam.distance = distance
    cam.elevation = -20
    cam.azimuth = 135


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ctrl", choices=FAULT_CTRL, default="lqr")
    ap.add_argument("--failed", type=int, default=1, help="rotor 1..4")
    ap.add_argument("--t-fail", type=float, default=3.0)
    ap.add_argument("--t-end", type=float, default=20.0)
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (live viewer)")
    ap.add_argument("--record", help="write an mp4 instead of opening the viewer")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--takeoff", action="store_true", help="start on the ground and take off first")
    a = ap.parse_args()

    fl = Flight(a.ctrl, a.failed - 1, a.t_fail, np.array([0.0, 0.0, 3.0]), takeoff=a.takeoff)
    m, d, body = fl.sim.m, fl.sim.d, fl.sim.body
    steps_per_frame = max(1, round(1.0 / (a.fps * fl.sim.dt)))

    if a.record:
        import imageio.v2 as imageio
        cam = mujoco.MjvCamera()
        track_camera(cam, body)
        n = 0
        m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720   # default offscreen buffer is 640x480
        writer = imageio.get_writer(a.record, fps=a.fps, quality=8, macro_block_size=8)   # streamed, not held in RAM
        with mujoco.Renderer(m, 720, 1280) as r:
            while fl.sim.t < a.t_end:
                for _ in range(steps_per_frame):
                    fl.step()
                r.update_scene(d, camera=cam)
                writer.append_data(r.render())
                n += 1
                if n % a.fps == 0:
                    print(fl.status())
        writer.close()
        print("wrote", a.record)
        return

    with mujoco.viewer.launch_passive(m, d) as v:
        track_camera(v.cam, body)
        wall0, last_print = time.perf_counter(), 0.0
        while v.is_running() and fl.sim.t < a.t_end:
            for _ in range(steps_per_frame):
                fl.step()
            v.sync()
            if fl.sim.t - last_print >= 1.0:
                print(fl.status())
                last_print = fl.sim.t
            lag = fl.sim.t / a.speed - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)
        print("done - close the viewer window to exit")
        while v.is_running():
            time.sleep(0.1)


if __name__ == "__main__":
    main()
