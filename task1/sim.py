"""MuJoCo simulation of the Skydio X2 with explicit aerodynamics, motor lag, rotor faults and a noisy gyro.

MuJoCo's built-in fluid model is switched off (density = 0): its inertia-box drag goes unstable at the
spin rates of relaxed hover and is not a rotor-aero model anyway.  We apply instead:
  * yaw damping       tau_z = -gamma * r        (Mueller & D'Andrea's model; gamma is an assumption)
  * translational drag F = -c_lin * v
  * motor lag          f_dot = (f_cmd - f) / tau_motor
"""
import mujoco
import numpy as np

from model import SCENE, QuadParams


class QuadSim:
    def __init__(self, p: QuadParams, dt=0.002, gyro_noise=0.0, seed=0):
        self.p = p
        self.m = mujoco.MjModel.from_xml_path(SCENE)
        self.m.opt.timestep = dt
        self.m.opt.density = 0.0
        self.m.opt.viscosity = 0.0
        self.m.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
        self.d = mujoco.MjData(self.m)
        self.body = self.m.body("x2").id
        k = p.m / self.m.body_mass[self.body]       # mass mismatch: scale mass and inertia together
        self.m.body_mass[self.body] *= k
        self.m.body_inertia[self.body] *= k
        self.dt = dt
        self.gyro_noise = gyro_noise
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self, pos=(0, 0, 3.0)):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[:3] = pos
        self.d.qpos[3:7] = [1, 0, 0, 0]
        self.f = np.full(4, self.p.m * self.p.g / 4)  # actual (lagged) rotor thrusts
        self.health = np.ones(4)                       # thrust multiplier per rotor: 1 healthy, 0 dead
        mujoco.mj_forward(self.m, self.d)

    # --- state accessors (body origin of the MuJoCo model; CoM offset is 5 cm along z_B) ---
    @property
    def t(self):
        return self.d.time

    @property
    def pos(self):
        return self.d.xipos[self.body].copy()      # CoM position, world

    @property
    def vel(self):
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, self.body, v, 0)
        return v[3:].copy()                         # CoM linear velocity, world frame

    @property
    def R(self):
        return self.d.xmat[self.body].reshape(3, 3).copy()  # body -> world

    @property
    def omega(self):
        return self.d.qvel[3:6].copy()              # body-frame angular velocity (free joint)

    def gyro(self):
        return self.omega + self.gyro_noise * self.rng.standard_normal(3)

    def step(self, f_cmd):
        p = self.p
        f_cmd = np.clip(f_cmd, 0.0, p.f_max)
        a = self.dt / (p.tau_motor + self.dt)
        self.f += a * (f_cmd - self.f)
        f_eff = self.f * self.health
        self.d.ctrl[:] = f_eff
        R = self.R
        tau_drag_body = np.array([0.0, 0.0, -p.gamma * self.omega[2]])
        self.d.xfrc_applied[self.body, :3] = -p.c_lin * self.vel
        self.d.xfrc_applied[self.body, 3:] = R @ tau_drag_body
        mujoco.mj_step(self.m, self.d)
        return f_eff
