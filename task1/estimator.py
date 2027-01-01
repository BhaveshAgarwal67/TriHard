"""State estimation in the relaxed-hover spin (Task 1d without the true-state shortcut).

Why a spin needs its own estimator.  A multirotor's accelerometer measures the specific force f = R^T (a - g):
thrust and drag, *not* gravity.  In relaxed hover the body z axis precesses about the vertical at |w| ~ 20 rad/s, so f
stays along z_B whatever the tilt and carries no tilt information.  A filter that treats f as "up" (Mahony / PX4's
attitude_estimator_q without acceleration compensation) pulls z_B towards vertical, i.e. towards the wrong attitude,
and its gyro-bias integrator learns that error as a bias.  Tilt is only observable through what it does to the
velocity: a tilt error eps tilts the integrated thrust, d(v_hat - v)/dt = eps x (R f), which GPS velocity sees.
The IMU is also 5 cm from the centre of mass, so it feels w x (w x r) ~ 20 m/s^2 at 20 rad/s, which an INS must remove.

Sensors (Sensors class; the plant is task1/sim.py, unchanged):
  gyro    w (1 + scale) + bias + noise, saturating at 2000 deg/s (34.9 rad/s)
  accel   at the body origin (IMU), r = origin - CoM: f = R^T (a_com - g) + w_dot x r + w x (w x r), + noise
  mag     R^T m_w + noise
  GPS     position and velocity at 10 Hz with noise
Estimators (Estimator class), all with the same exact quaternion integration of the gyro:
  'gravity'   Mahony: tilt correction k_acc (f_hat x R^T e3), plus mag yaw and a gyro-bias integrator
  'velocity'  INS: v, p integrated from R f + g, GPS corrects v and p, and the tilt is corrected from the velocity
              innovation:  delta_world = k_tilt (F x dv) / |F|^2,  F = mean R f over the GPS interval
  'velocity+lever'  as 'velocity', with the lever-arm term w x (w x r) + w_dot x r removed from f first
The controllers then receive R_hat, w - b_hat, p_hat, v_hat instead of the simulator's true state.
"""
import numpy as np

E3 = np.array([0.0, 0.0, 1.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def expm_so3(phi):
    th = np.linalg.norm(phi)
    K = skew(phi)
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th**2 * K @ K


def orthonormalize(R):
    u, _, vt = np.linalg.svd(R)
    return u @ vt


class Sensors:
    def __init__(self, sim, seed=1, gyro_noise=0.003, gyro_bias=(0.01, -0.008, 0.005), gyro_scale=0.003,
                 gyro_max=np.radians(2000), acc_noise=0.05, mag_noise=0.01, gps_rate=10.0, gps_pos_noise=0.05,
                 gps_vel_noise=0.05):
        self.sim, self.rng = sim, np.random.default_rng(seed)
        self.gn, self.gb, self.gs, self.gmax = gyro_noise, np.array(gyro_bias), gyro_scale, gyro_max
        self.an, self.mn = acc_noise, mag_noise
        self.gps_dt, self.gps_pn, self.gps_vn = 1.0 / gps_rate, gps_pos_noise, gps_vel_noise
        self.m_w = np.array([0.22, 0.0, -0.42])                  # magnetic field, world (ENU-ish, normalised later)
        m = sim.m
        self.r_imu = -m.body_ipos[sim.body].copy()               # IMU (body origin) relative to the CoM, body frame
        self.t_gps = -1.0
        self.v_prev, self.w_prev = sim.vel, sim.omega

    def read(self):
        s, dt = self.sim, self.sim.dt
        R, w, v = s.R, s.omega, s.vel
        a_com = (v - self.v_prev) / dt
        w_dot = (w - self.w_prev) / dt
        self.v_prev, self.w_prev = v, w
        g = np.array([0, 0, -s.p.g])
        r = self.r_imu
        f = R.T @ (a_com - g) + np.cross(w_dot, r) + np.cross(w, np.cross(w, r))
        out = dict(
            gyro=np.clip(w * (1 + self.gs) + self.gb + self.gn * self.rng.standard_normal(3), -self.gmax, self.gmax),
            acc=f + self.an * self.rng.standard_normal(3),
            mag=R.T @ self.m_w + self.mn * self.rng.standard_normal(3),
            gps=None)
        if s.t - self.t_gps >= self.gps_dt - 1e-9:
            self.t_gps = s.t
            out["gps"] = (s.pos + self.gps_pn * self.rng.standard_normal(3), v + self.gps_vn * self.rng.standard_normal(3))
        return out


class Estimator:
    def __init__(self, sim, sensors, mode="velocity+lever", k_acc=0.2, k_mag=0.1, k_bias=0.05, k_tilt=0.5,
                 k_vel=0.6, k_pos=0.3, k_bias_vel=0.02):
        self.mode, self.dt, self.sens = mode, sim.dt, sensors
        self.k = dict(acc=k_acc, mag=k_mag, bias=k_bias, tilt=k_tilt, vel=k_vel, pos=k_pos, bias_vel=k_bias_vel)
        self.R, self.b = sim.R, np.zeros(3)                       # start converged (the healthy flight before t_f)
        self.v, self.p = sim.vel, sim.pos
        self.g = np.array([0, 0, -sim.p.g])
        self.m_ref = sensors.m_w / np.linalg.norm(sensors.m_w)
        self.F_sum, self.F_n = np.zeros(3), 0
        self.w_prev = np.zeros(3)
        self.r_imu_from_com = sensors.r_imu

    def update(self, z):
        dt, k = self.dt, self.k
        w = z["gyro"] - self.b
        corr = np.zeros(3)                                        # body-frame correction rate
        # yaw from the magnetometer (horizontal projection only, so it never touches tilt)
        m_w = self.R @ (z["mag"] / max(np.linalg.norm(z["mag"]), 1e-9))
        mh, rh = m_w[:2], self.m_ref[:2]
        yaw_err = np.arctan2(rh[0] * mh[1] - rh[1] * mh[0], rh @ mh)   # angle from reference to measured
        corr += self.R.T @ (-k["mag"] * yaw_err * E3)
        f = z["acc"].copy()
        if self.mode == "velocity+lever":
            w_dot = (w - self.w_prev) / dt
            r = self.r_imu_from_com
            f -= np.cross(w_dot, r) + np.cross(w, np.cross(w, r))
        self.w_prev = w
        if self.mode == "gravity":
            fn = f / max(np.linalg.norm(f), 1e-9)
            e = np.cross(fn, self.R.T @ E3)                       # rotate z_B estimate so that f_hat points "up"
            corr += k["acc"] * e
            self.b -= k["bias"] * e * dt
        # attitude propagation (exact exponential of the corrected rate)
        self.R = orthonormalize(self.R @ expm_so3((w + corr) * dt))
        # translational INS (all modes; 'gravity' uses it only to give the controllers p and v)
        F = self.R @ f
        self.F_sum += F
        self.F_n += 1
        self.v += (F + self.g) * dt
        self.p += self.v * dt
        if z["gps"] is not None:
            p_gps, v_gps = z["gps"]
            dv, dp = v_gps - self.v, p_gps - self.p
            gps_dt = self.sens.gps_dt
            if self.mode != "gravity" and self.F_n:
                Fm = self.F_sum / self.F_n                        # mean specific force over the interval (~ +g up)
                delta = k["tilt"] * np.cross(Fm, dv) / (Fm @ Fm) / gps_dt  # world rotation rate that removes eps
                delta[2] = 0.0                                    # tilt only; yaw comes from the magnetometer
                self.R = orthonormalize(expm_so3(delta * gps_dt) @ self.R)
                self.b -= k["bias_vel"] * (self.R.T @ delta) * gps_dt
            self.v += k["vel"] * dv + k["pos"] * dp / gps_dt * 0.1
            self.p += k["pos"] * dp
            self.F_sum, self.F_n = np.zeros(3), 0
        return dict(R=self.R.copy(), omega=z["gyro"] - self.b, pos=self.p.copy(), vel=self.v.copy())


def attitude_error_deg(R_hat, R):
    """Tilt error (angle between estimated and true z_B) and total rotation error, degrees."""
    R_hat, R = np.atleast_3d(R_hat).reshape(-1, 3, 3), np.atleast_3d(R).reshape(-1, 3, 3)
    tilt = np.degrees(np.arccos(np.clip(np.einsum("ni,ni->n", R_hat[:, :, 2], R[:, :, 2]), -1, 1)))
    E = np.einsum("nji,njk->nik", R_hat, R)
    tot = np.degrees(np.arccos(np.clip((np.trace(E, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return tilt, tot
