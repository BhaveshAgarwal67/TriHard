"""Quadrotor parameters and rigid-body model shared by the maths (equilibrium.py) and the MuJoCo benchmark.

Single source of truth: geometry, mass and inertia are read from the MuJoCo Skydio X2 model, so the
equilibrium computed on paper is the one the simulator should settle into.

Conventions (MuJoCo / ENU style):
  world W: z up, gravity -g e3.  body B: x forward, y left, z up (thrust direction).
  rotor i at body position (x_i, y_i), thrust f_i >= 0 along +z_B,
  reaction torque about z_B = kappa_i * f_i  (kappa_i = +-kappa, sign = spin direction).
"""
import os
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "..", "models", "skydio_x2", "scene.xml")


@dataclass
class QuadParams:
    m: float
    J: np.ndarray            # 3x3 inertia about CoM, body axes [kg m^2]
    r: np.ndarray            # 4x2 rotor (x, y) relative to CoM [m]
    kappa: np.ndarray        # 4 yaw-torque-per-thrust coefficients [m]
    f_max: float             # max thrust per rotor [N]
    g: float = 9.81
    gamma: float = 7.5e-3    # yaw aerodynamic damping tau_z = -gamma r [N m s] (assumption, swept in benchmark)
    c_lin: float = 0.25      # translational drag F = -c_lin v [N s/m] (assumption, small)
    tau_motor: float = 0.03  # first-order rotor thrust time constant [s] (assumption, typical 5" - 7" props)
    B: np.ndarray = field(init=False)

    def __post_init__(self):
        # allocation matrix: [T, tau_x, tau_y, tau_z]^T = B f
        self.B = np.vstack([np.ones(4), self.r[:, 1], -self.r[:, 0], self.kappa])
        self.Jinv = np.linalg.inv(self.J)


def load_params(**overrides) -> QuadParams:
    import mujoco  # lazy: x500_params() is also used by scripts that run without MuJoCo
    m = mujoco.MjModel.from_xml_path(SCENE)
    b = m.body("x2").id
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.body_iquat[b])
    R = R.reshape(3, 3)
    J = R @ np.diag(m.body_inertia[b]) @ R.T          # principal frame -> body frame
    com = m.body_ipos[b]
    r = np.array([m.site_pos[m.actuator_trnid[i, 0]][:2] - com[:2] for i in range(4)])
    kappa = m.actuator_gear[:, 5].copy()
    p = QuadParams(m=float(m.body_subtreemass[b]), J=J, r=r, kappa=kappa,
                   f_max=float(m.actuator_ctrlrange[0, 1]), g=-m.opt.gravity[2])
    for k, v in overrides.items():
        setattr(p, k, v)
    p.__post_init__()
    return p


def x500_params(**overrides) -> QuadParams:
    """PX4 Gazebo x500 (Tools/simulation/gz/models/x500*), expressed in body FLU about the CoM.

    Rotor numbering = PX4 motor numbering (SIM_GZ_EC_FUNC1..4 = 101..104 -> gz rotor_0..3):
      0 front-right ccw, 1 rear-left ccw, 2 front-left cw, 3 rear-right cw.
    MulticopterMotorModel: thrust = k w^2 (k = 8.54858e-6, w <= 1000 rad/s -> 8.55 N), reaction torque
    -turningDirection * 0.016 * thrust (ccw = +1).  Rotor drag  F = -c_d |w| v_perp  on each rotor link gives
    yaw damping gamma = c_d r^2 sum|w_i| ~ 8.06e-5 * 0.0606 * 2650 = 0.013 N m s at three-rotor hover.
    """
    m_rotor, arm = 0.016076923076923075, 0.174
    r = np.array([[arm, -arm], [-arm, arm], [arm, arm], [-arm, -arm]])
    J = np.diag([0.021667, 0.021667, 0.04])
    J += m_rotor * np.diag([4 * (arm**2 + 0.06**2), 4 * (arm**2 + 0.06**2), 4 * 2 * arm**2])
    p = QuadParams(m=2.0 + 4 * m_rotor, J=J, r=r, kappa=0.016 * np.array([-1.0, -1.0, 1.0, 1.0]),
                   f_max=8.54858e-6 * 1000.0**2, gamma=0.013, c_lin=0.2, tau_motor=0.02)
    for k, v in overrides.items():
        setattr(p, k, v)
    p.__post_init__()
    return p


def body_torque(p: QuadParams, f, w):
    """Total torque on the body: rotor thrust moments + reaction torques + yaw damping."""
    tau = p.B[1:] @ f
    tau[2] -= p.gamma * w[2]
    return tau


def omega_dot(p: QuadParams, f, w):
    """Euler's equation  J w_dot = tau - w x J w."""
    return p.Jinv @ (body_torque(p, f, w) - np.cross(w, p.J @ w))


if __name__ == "__main__":
    p = load_params()
    np.set_printoptions(precision=5, suppress=True)
    print("m =", p.m, "kg   g =", p.g)
    print("J =\n", p.J)
    print("rotor xy =\n", p.r)
    print("kappa =", p.kappa, " f_max =", p.f_max)
    print("B =\n", p.B)
    print("hover thrust per rotor (4 rotors) =", p.m * p.g / 4, "N; thrust/weight =", 4 * p.f_max / (p.m * p.g))
