"""Controllers compared in the Task 1d benchmark.

All share the same outer position loop (PD on position -> desired acceleration a_des, world frame).

  StockPD          4-rotor cascaded PD with yaw hold (what PX4 does by default).  Ignores the fault.
  YawFreePD        after detection: reduced-attitude PD that points z_B along a_des and gives up yaw;
                   3x3 allocation over the remaining rotors for [T, tau_x, tau_y]  ("PID with yaw given up").
  RelaxedHoverLQR  after detection: Mueller & D'Andrea primary-axis controller - LQR on the linearised
                   rotational dynamics about the relaxed-hover equilibrium (rho = f_opp / f_adj).
"""
import numpy as np
from scipy.linalg import solve_continuous_are

import equilibrium
from model import QuadParams, omega_dot

E3 = np.array([0.0, 0.0, 1.0])


class PositionLoop:
    def __init__(self, kp=(2.0, 2.0, 4.0), kd=(2.5, 2.5, 3.5), a_xy_max=4.0):
        self.kp, self.kd, self.a_xy_max = np.array(kp), np.array(kd), a_xy_max

    def __call__(self, p: QuadParams, pos, vel, p_ref):
        a = self.kp * (p_ref - pos) - self.kd * vel
        n_xy = np.linalg.norm(a[:2])
        if n_xy > self.a_xy_max:
            a[:2] *= self.a_xy_max / n_xy
        return a + p.g * E3          # desired specific thrust direction (world)


# After a rotor failure the horizontal response is limited by the slow primary-axis dynamics (spin-up time
# constant Izz/gamma ~ 8 s, nutation at ~|w|).  The nominal xy gains then drive the 3 rotors into saturation
# and a limit cycle (front-rotor failure: 37 % saturation, never recovers); halving the xy bandwidth fixes it.
FAULT_KP, FAULT_KD = (0.6, 0.6, 4.0), (1.2, 1.2, 3.5)


def yaw_of(R):
    return np.arctan2(R[1, 0], R[0, 0])


class StockPD:
    """Nominal controller: thrust vector + yaw hold, 4x4 inverse allocation, clipped."""
    name = "stock PD (4 rotors, yaw hold)"

    def __init__(self, p: QuadParams):
        self.p, self.pos_loop = p, PositionLoop()
        self.Binv = np.linalg.inv(p.B)
        self.kR, self.kw = np.array([40.0, 40.0, 8.0]), np.array([9.0, 9.0, 3.0])

    def __call__(self, s, p_ref, yaw_ref=0.0):
        p = self.p
        a = self.pos_loop(p, s["pos"], s["vel"], p_ref)
        R, w = s["R"], s["omega"]
        z_d = a / np.linalg.norm(a)
        x_c = np.array([np.cos(yaw_ref), np.sin(yaw_ref), 0.0])
        y_d = np.cross(z_d, x_c); y_d /= np.linalg.norm(y_d)
        R_d = np.column_stack([np.cross(y_d, z_d), y_d, z_d])
        E = 0.5 * (R_d.T @ R - R.T @ R_d)                   # SO(3) attitude error (Lee et al. 2010)
        e_R = np.array([E[2, 1], E[0, 2], E[1, 0]])
        tau = p.J @ (-self.kR * e_R - self.kw * w) + np.cross(w, p.J @ w)
        T = p.m * a @ R[:, 2]
        return self.Binv @ np.r_[T, tau]


class YawFreePD:
    """Reduced attitude control of z_B only; yaw torque is whatever the 3 rotors produce."""
    name = "yaw-free PD (3 rotors, z_B -> a_des)"

    def __init__(self, p: QuadParams, failed: int, kR=40.0, kw=9.0):
        self.p, self.pos_loop, self.failed = p, PositionLoop(FAULT_KP, FAULT_KD), failed
        self.alive = [i for i in range(4) if i != failed]
        self.Ainv = np.linalg.inv(p.B[:3, self.alive])     # [T, tau_x, tau_y] = A f_alive
        self.kR, self.kw = kR, kw

    def __call__(self, s, p_ref, yaw_ref=None):
        p = self.p
        a = self.pos_loop(p, s["pos"], s["vel"], p_ref)
        R, w = s["R"], s["omega"]
        z_d_B = R.T @ (a / np.linalg.norm(a))
        e = np.array([-z_d_B[1], z_d_B[0]])                 # (z_B x z_d) in body, x/y components
        tau_xy = p.J[:2, :2] @ (self.kR * e - self.kw * w[:2]) + np.cross(w, p.J @ w)[:2]
        T = p.m * a @ R[:, 2]
        f = np.zeros(4)
        f[self.alive] = self.Ainv @ np.r_[T, tau_xy]
        return f


class RelaxedHoverLQR:
    """Primary-axis LQR (Mueller & D'Andrea 2014) around the relaxed-hover equilibrium.

    State x = [w - w_bar (3), n_xy - n_bar_xy (2)], where n is the desired thrust-average direction
    (from the position loop) expressed in the body frame.  Input u = thrust deviation of the 3 live rotors.
    Dynamics:  w_dot = J^-1 (tau(f, w) - w x J w),   n_dot = -w x n   (world-fixed vector seen from the body).
    """
    name = "relaxed-hover LQR (Mueller primary axis)"

    def __init__(self, p: QuadParams, failed: int, rho=0.5, Q=(1, 1, 0.05, 40, 40), Rw=0.5,
                 thrust="divide", desat=False, recovery_tilt=None):
        """Options added for the PX4/Gazebo x500 (defaults = Task 1 behaviour):
        thrust='project'  collective T = m |a| n_z / n_bar_z instead of m |a| / n_z: no thrust boost when tilted,
                          which leaves rotor headroom for torque during the recovery transient;
        desat=True        if a rotor exceeds f_max, shift all live rotors down (keeps the torque-producing
                          differential, sacrifices collective) before clipping;
        recovery_tilt=deg attitude first: fade out the horizontal position loop while tilt > this angle."""
        self.thrust_mode, self.desat, self.recovery_tilt = thrust, desat, recovery_tilt
        self.p, self.pos_loop, self.failed = p, PositionLoop(FAULT_KP, FAULT_KD), failed
        self.alive = [i for i in range(4) if i != failed]
        eq = equilibrium.solve(p, rho, failed)
        self.f_bar, self.w_bar, self.n_bar = eq["f"], eq["w"], eq["n"]
        self.T_bar = self.f_bar.sum()
        self.A, self.B = self._linearise()
        Qm, Rm = np.diag(Q), Rw * np.eye(3)
        P = solve_continuous_are(self.A, self.B, Qm, Rm)
        self.K = np.linalg.solve(Rm, self.B.T @ P)
        ctrb = np.hstack([np.linalg.matrix_power(self.A, k) @ self.B for k in range(5)])
        self.ctrb_rank = np.linalg.matrix_rank(ctrb)
        self.cl_poles = np.linalg.eigvals(self.A - self.B @ self.K)

    def _dyn(self, x, u):
        p = self.p
        w = self.w_bar + x[:3]
        nxy = self.n_bar[:2] + x[3:]
        n = np.r_[nxy, np.sqrt(max(1 - nxy @ nxy, 1e-9))]
        f = self.f_bar.copy()
        f[self.alive] += u
        return np.r_[omega_dot(p, f, w), (-np.cross(w, n))[:2]]

    def _linearise(self, h=1e-6):
        x0, u0 = np.zeros(5), np.zeros(3)
        f0 = self._dyn(x0, u0)
        A = np.column_stack([(self._dyn(x0 + h * np.eye(5)[i], u0) - f0) / h for i in range(5)])
        B = np.column_stack([(self._dyn(x0, u0 + h * np.eye(3)[i]) - f0) / h for i in range(3)])
        return A, B

    def __call__(self, s, p_ref, yaw_ref=None):
        p = self.p
        a = self.pos_loop(p, s["pos"], s["vel"], p_ref)
        R, w = s["R"], s["omega"]
        if self.recovery_tilt is not None:
            tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
            beta = np.clip((2 * self.recovery_tilt - tilt) / self.recovery_tilt, 0.0, 1.0)
            a[:2] *= beta
        n_B = R.T @ (a / np.linalg.norm(a))
        x = np.r_[w - self.w_bar, n_B[:2] - self.n_bar[:2]]
        if self.thrust_mode == "project":
            T_des = p.m * np.linalg.norm(a) * max(n_B[2], 0.0) / self.n_bar[2]
        else:  # thrust along z_B, its component along n must deliver m|a|
            T_des = p.m * np.linalg.norm(a) / max(n_B[2], 0.5)
        f = self.f_bar * (T_des / self.T_bar)
        f[self.alive] += -self.K @ x
        f[self.failed] = 0.0
        if self.desat:
            over = f[self.alive].max() - p.f_max
            if over > 0:
                f[self.alive] -= over
            f = np.clip(f, 0.0, p.f_max)
        return f


class HybridFTC:
    """Two-phase fault-tolerant controller (added for the PX4/Gazebo x500, whose failed-rotor torque gives about
    2x the X2's angular acceleration).

    Phase 1, spin-up:  reduced-attitude yaw-free PD (z_B -> vertical, altitude hold only, no horizontal position
    loop).  It needs no gyroscopic stiffness, so it holds attitude while the yaw torque spins the vehicle up.
    Phase 2, relaxed hover: the primary-axis LQR, once |r| > handover * |r_bar| and tilt < max_tilt_deg.
    The switch is one-way.
    """
    name = "hybrid: yaw-free spin-up -> relaxed-hover LQR"

    def __init__(self, p: QuadParams, failed: int, rho=0.5, handover=0.85, max_tilt_deg=25.0, lqr_kwargs=None,
                 kR=60.0, kw=12.0, v_return=0.5, a_xy_max=2.0):
        self.p, self.failed = p, failed
        self.lqr = RelaxedHoverLQR(p, failed, rho=rho, **(lqr_kwargs or {}))
        self.lqr.pos_loop.a_xy_max = a_xy_max
        self.v_return, self.anchor, self.t_lqr = v_return, None, 0.0
        self.spinup = YawFreePD(p, failed, kR=kR, kw=kw)
        self.spinup.pos_loop = PositionLoop(kp=(0.0, 0.0, 4.0), kd=(0.0, 0.0, 3.5))   # attitude + altitude only
        self.r_switch = handover * abs(self.lqr.w_bar[2])
        self.max_tilt = max_tilt_deg
        self.phase = 1
        self.f_bar, self.w_bar = self.lqr.f_bar, self.lqr.w_bar

    def __call__(self, s, p_ref, yaw_ref=None, dt=0.0025):
        if self.phase == 1:
            tilt = np.degrees(np.arccos(np.clip(s["R"][2, 2], -1, 1)))
            if abs(s["omega"][2]) > self.r_switch and tilt < self.max_tilt:
                self.phase = 2
                self.anchor = np.array(s["pos"], dtype=float)   # hold here first, then walk back to p_ref
        if self.phase == 1:
            return np.clip(self.spinup(s, p_ref), 0.0, self.p.f_max)
        step = np.asarray(p_ref, dtype=float) - self.anchor
        dist = np.linalg.norm(step)
        if dist > 1e-6:
            self.anchor += step * min(1.0, self.v_return * dt / dist)
        return self.lqr(s, self.anchor)


class DelayCompensator:
    """Smith-predictor-style latency compensation for a fault-tolerant controller (offboard loop delay).

    Before calling the wrapped controller, (R, w) are propagated forward by `delay` seconds with the rigid-body
    model, driven by the thrust the rotors are expected to produce over that interval (command history through
    the first-order motor lag).  Identified for PX4 SITL + Gazebo: about 16 ms transport + 20 ms motor lag.
    """

    def __init__(self, ctrl, p: QuadParams, delay=0.02, substeps=5):
        from collections import deque
        self.ctrl, self.p, self.delay, self.substeps = ctrl, p, delay, substeps
        self.hist = deque()                  # (t, f_cmd)
        self.f_hat = None
        self.t = 0.0
        self.name = f"{ctrl.name} + {delay * 1e3:.0f} ms delay compensation"

    def __getattr__(self, k):                # expose wrapped controller state (e.g. hybrid phase)
        return getattr(self.__dict__["ctrl"], k)

    def __call__(self, s, p_ref, dt=0.0025):
        p = self.p
        self.t += dt
        if self.f_hat is None:
            self.f_hat = getattr(self.ctrl, "f_bar", np.full(4, p.m * p.g / 4)).copy()
        # thrust actually being produced now = commands older than `delay`, through the motor lag
        while self.hist and self.hist[0][0] <= self.t - self.delay:
            _, fc = self.hist.popleft()
            self.f_hat += dt / (p.tau_motor + dt) * (fc - self.f_hat)
            break
        pending = [fc for (_, fc) in self.hist]
        R, w = s["R"].copy(), s["omega"].copy()
        h = self.delay / self.substeps
        f = self.f_hat.copy()
        for k in range(self.substeps):
            if pending:
                f += h / (p.tau_motor + h) * (pending[min(len(pending) - 1, k * len(pending) // self.substeps)] - f)
            w_dot = omega_dot(p, f, w)
            ang = w * h
            th = np.linalg.norm(ang)
            if th > 1e-9:
                kx = np.array([[0, -ang[2], ang[1]], [ang[2], 0, -ang[0]], [-ang[1], ang[0], 0]]) / th
                R = R @ (np.eye(3) + np.sin(th) * kx + (1 - np.cos(th)) * kx @ kx)
            w = w + w_dot * h
        s2 = dict(s, R=R, omega=w)
        f_cmd = self.ctrl(s2, p_ref, dt=dt) if hasattr(self.ctrl, "anchor") else self.ctrl(s2, p_ref)
        self.hist.append((self.t, np.array(f_cmd, dtype=float)))
        return f_cmd
