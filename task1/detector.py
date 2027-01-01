"""Model-based rotor-failure detector: angular-acceleration (torque) residual + least-squares isolation.

  torque residual   r_k = J * w_dot_meas_k - ( B_tau f_hat_k - w x J w - gamma r e3 )
  where f_hat is the commanded thrust passed through the known motor lag model, and w_dot_meas is a
  low-pass filtered derivative of the gyro.  If rotor i loses a fraction d of its thrust,
      r ~= -d f_hat_i * b_i ,  b_i = [y_i, -x_i, kappa_i]   (column i of the torque rows of B)
  Isolation: fit d_i = -(b_i . r_mean) / (f_hat_i |b_i|^2) for every rotor, on the residual averaged over
  the persistence window, and choose the rotor whose fit leaves the smallest residual.  Decision: |r_xy| > threshold for `persist` consecutive samples.
"""
import numpy as np

from model import QuadParams, body_torque


class ResidualDetector:
    def __init__(self, p: QuadParams, dt, threshold=0.20, persist=5, cutoff_hz=40.0):
        self.p, self.dt, self.thr, self.persist = p, dt, threshold, persist
        self.cutoff_hz = cutoff_hz
        self.f_hat = np.full(4, p.m * p.g / 4)
        self.w_prev = None
        self.wdot = np.zeros(3)
        self.count = 0
        self.window = []
        self.detected = None       # (time, rotor, estimated loss fraction)
        self.Bt = p.B[1:]          # 3x4 torque columns b_i

    def update(self, t, gyro, f_cmd, wdot=None, dt=None):
        """wdot: optional externally filtered angular acceleration (e.g. PX4 vehicle_angular_velocity.xyz_derivative);
        dt: optional actual sample time when samples are not evenly spaced."""
        p = self.p
        dt = self.dt if dt is None else dt
        a = dt / (p.tau_motor + dt)
        self.f_hat += a * (np.clip(f_cmd, 0, p.f_max) - self.f_hat)
        if wdot is not None:
            self.wdot = np.asarray(wdot, dtype=float)
        else:
            if self.w_prev is None:
                self.w_prev = gyro
                return None
            raw = (gyro - self.w_prev) / dt
            self.w_prev = gyro
            alpha = dt / (dt + 1.0 / (2 * np.pi * self.cutoff_hz))
            self.wdot += alpha * (raw - self.wdot)
        res = p.J @ self.wdot - (body_torque(p, self.f_hat, gyro) - np.cross(gyro, p.J @ gyro))
        self.res = res
        if self.detected is not None:
            return self.detected
        if np.linalg.norm(res[:2]) > self.thr:
            self.count += 1
            self.window.append(res)
        else:
            self.count, self.window = 0, []
        if self.count >= self.persist:
            res = np.mean(self.window, axis=0)
            fits = []
            for i in range(4):
                b = self.Bt[:, i]
                d = -(b @ res) / (max(self.f_hat[i], 1e-3) * (b @ b))
                fits.append((np.linalg.norm(res + d * self.f_hat[i] * b), i, d))
            _, rotor, loss = min(fits)
            self.detected = (t, rotor, float(np.clip(loss, 0, 1)))
        return self.detected
