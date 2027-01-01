#!/usr/bin/env python3
"""Offline replay of the PX4 module fault_detector (task2/px4_ext/src/modules/fault_detector) on a .ulg.

Same equations, same state machine, same inputs (vehicle_angular_velocity, actuator_motors, esc_status,
vehicle_land_detected, vehicle_command markers), so a detector setting can be re-evaluated on logged flights without
flying again (Task 2c tuning).  `validate()` checks the replay against what the module logged onboard.

  .venv/bin/python task2/fdi_replay.py task2/logs/smoke1.ulg                 # replay with the logged parameters
  .venv/bin/python task2/fdi_replay.py task2/logs/smoke1.ulg FD_THR=0.08 FD_MATCH=1
"""
import sys
from dataclasses import dataclass, field

import numpy as np
from pyulog import ULog

MAV_CMD_USER_1 = 31010
STOP, PROP, PARTIAL, INTERMITTENT, TOTAL = 1, 2, 3, 4, 5
NAMES = {0: "none", 1: "stop", 2: "prop", 3: "partial", 4: "intermittent", 5: "total(IMU)"}
PARAM_DEFAULTS = dict(FD_EN=1, FD_THR=0.3, FD_PERSIST=3, FD_MATCH=0, FD_TAU_MOT=0.02, FD_TAU_DN=0.0, FD_DELAY=0, FD_KAPPA=0.0, FD_AIR_T=0.0, FD_BIAS_HZ=0.0, FD_RC_RULE=0, FD_PROP_ETA=0.7, FD_DRAG=0.0, FD_GEOM=0, FD_LX=0.174, FD_LY=0.174, FD_KM=0.016,  # defaults = what the campaign logs ran with when a parameter was not logged
                      FD_KF=8.54858e-6, FD_WMIN=150.0,
                      FD_WMAX=1250.0, FD_IXX=0.023845, FD_IYY=0.023845, FD_IZZ=0.043894, FD_IXZ=0.0, FD_GAMMA=0.012,
                      FD_CLS_T=0.5, FD_TOT_LOSS=0.8, FD_RPM_EN=1, FD_REARM_T=2.0, IMU_DGYRO_CUTOFF=30.0)


@dataclass
class Flight:
    """Inputs of the module, aligned to the gyro samples."""
    t: np.ndarray                 # gyro timestamp_sample [s]
    w: np.ndarray                 # (n,3) FRD rad/s
    wdot: np.ndarray              # (n,3)
    f_cmd: np.ndarray             # (n,4) thrust commanded by PX4 [N] (zero-order hold of actuator_motors)
    w_esc: np.ndarray             # (n,4) ESC speed [rad/s]
    esc_age: np.ndarray           # (n,) s since the last esc_status
    landed: np.ndarray            # (n,) bool
    B: np.ndarray                 # (3,4)
    params: dict
    t_inj: float = None           # injection marker [s]
    inj_motor: int = -1
    inj_type: int = 0
    inj_sev: float = 0.0
    upset: np.ndarray = None      # (n,) bool, near a ground-truth upset (tilt > 60 deg)
    v_body: np.ndarray = None     # (n,3) FRD velocity from vehicle_local_position + vehicle_attitude (FD_DRAG)
    B_ca: np.ndarray = None       # (3,4) from CA_ROTORi_* (FD_GEOM 0)
    t_gt: np.ndarray = None       # ground-truth body rates (simulator), test-harness labelling only
    w_gt: np.ndarray = None
    onboard: dict = field(default_factory=dict)   # what the module logged


def _zoh(t_src, v_src, t):
    idx = np.searchsorted(t_src, t, side="right") - 1
    out = v_src[np.clip(idx, 0, None)]
    out[idx < 0] = 0
    return out, idx


def load(path):
    u = ULog(path)
    T = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    P = dict(PARAM_DEFAULTS)
    P.update({k: v for k, v in u.initial_parameters.items() if k in PARAM_DEFAULTS})
    B = np.zeros((3, 4))   # FD_GEOM 0; see geometry() for FD_GEOM 1
    for i in range(4):
        B[:, i] = (-u.initial_parameters.get(f"CA_ROTOR{i}_PY", 0.0), u.initial_parameters.get(f"CA_ROTOR{i}_PX", 0.0),
                   u.initial_parameters.get(f"CA_ROTOR{i}_KM", 0.0))
    av = T["vehicle_angular_velocity"]
    t_us = av["timestamp_sample"].astype(np.int64)
    t_pub = av["timestamp"].astype(np.int64)
    w = np.column_stack([av[f"xyz[{k}]"] for k in range(3)])
    wdot = np.column_stack([av[f"xyz_derivative[{k}]"] for k in range(3)])
    am = T["actuator_motors"]
    u_m = np.column_stack([am[f"control[{k}]"] for k in range(4)])
    fin = np.isfinite(u_m)
    wm = P["FD_WMIN"] + np.clip(np.nan_to_num(u_m), 0, 1) * (P["FD_WMAX"] - P["FD_WMIN"])
    f_m = np.where(fin, P["FD_KF"] * wm**2, 0.0)
    f_cmd, _ = _zoh(am["timestamp"].astype(np.int64), f_m, t_pub)
    es = T.get("esc_status")
    if es is not None:
        we = np.column_stack([es[f"esc[{k}].esc_rpm"] for k in range(4)]).astype(float)
        w_esc, idx = _zoh(es["timestamp"].astype(np.int64), we, t_pub)
        esc_age = np.where(idx >= 0, (t_us - es["timestamp"][np.clip(idx, 0, None)].astype(np.int64)) * 1e-6, 1e9)
    else:
        w_esc, esc_age = np.zeros((len(t_us), 4)), np.full(len(t_us), 1e9)
    ld = T["vehicle_land_detected"]
    landed, idx = _zoh(ld["timestamp"].astype(np.int64), ld["landed"].astype(bool), t_pub)
    landed = np.where(idx >= 0, landed, True).astype(bool)
    upset = np.zeros(len(t_us), bool)
    fl = Flight(t=t_us * 1e-6, w=w, wdot=wdot, f_cmd=f_cmd, w_esc=w_esc, esc_age=esc_age, landed=landed, B=B, params=P, upset=upset)
    vc = T["vehicle_command"]
    mk = (vc["command"] == MAV_CMD_USER_1) & (vc["param1"] == 1)
    if mk.any():
        k = np.flatnonzero(mk)[0]
        fl.t_inj, fl.inj_motor, fl.inj_type, fl.inj_sev = vc["timestamp"][k] * 1e-6, int(vc["param2"][k]), int(vc["param3"][k]), float(vc["param4"][k])
    # upset mask: within 2 s of a ground-truth tilt > 60 deg *before* any injection (a non-motor event, e.g. a PX4
    # flip after a setpoint step); used to report such events separately from false alarms
    ga = T.get("vehicle_attitude_groundtruth")
    if ga is not None:
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (ga["q[1]"] ** 2 + ga["q[2]"] ** 2), -1, 1)))
        tb_all = ga["timestamp"][tilt > 60].astype(np.int64)
        if fl.t_inj is not None:
            tb_all = tb_all[tb_all < fl.t_inj * 1e6]
        for tb in tb_all[::25]:
            fl.upset |= np.abs(t_us - tb) < 2_000_000
    if "motor_fault_status" in T:
        fl.onboard = T["motor_fault_status"]
    lp, at = T.get("vehicle_local_position"), T.get("vehicle_attitude")
    if lp is not None and at is not None:   # latest sample published before each gyro sample (module: Subscription)
        kl = np.searchsorted(lp["timestamp"].astype(np.int64), t_pub, side="right") - 1
        ka = np.searchsorted(at["timestamp"].astype(np.int64), t_pub, side="right") - 1
        v = np.column_stack([lp[k] for k in ("vx", "vy", "vz")])[kl.clip(0)]
        v[kl < 0] = 0
        q = np.column_stack([at[f"q[{i}]"] for i in range(4)])[ka.clip(0)]
        q[ka < 0] = (1, 0, 0, 0)
        fl.v_body = quat_rotate_inverse(q, v)
    gw = T.get("vehicle_angular_velocity_groundtruth")
    if gw is not None:
        fl.t_gt = gw["timestamp"] * 1e-6
        fl.w_gt = np.column_stack([gw[f"xyz[{k}]"] for k in range(3)])
    fl.B_ca = B
    fl.B = geometry(fl, P)
    return fl


def sim_stall(fl, t_alarm, r, win=0.08):
    """Test-harness label (never used by the detector): was an alarm at t_alarm a simulator actuation stall?
    Over the `win` s before the alarm, the modelled torque predicts a rate change dw_pred = J^-1 int (J w_dot - r) dt;
    the simulator's ground-truth rates show dw_true.  A stall (the Gazebo motors not yet applying commands PX4 sent,
    see the report) is a large predicted change with < 25 % of it in the truth.  A real rotor fault is the opposite:
    the body rotates more than predicted.  Returns (is_stall, dw_pred, dw_true)."""
    if getattr(fl, "t_gt", None) is None:
        return False, np.nan, np.nan
    P = fl.params
    J = np.array([P["FD_IXX"], P["FD_IYY"]])
    m = (fl.t > t_alarm - win) & (fl.t <= t_alarm)
    dt = np.diff(fl.t, prepend=fl.t[0])[m]
    tau = fl.wdot[m, :2] * J - r[m, :2]
    dw_pred = np.linalg.norm((tau / J * dt[:, None]).sum(0))
    k0, k1 = np.searchsorted(fl.t_gt, [t_alarm - win, t_alarm]).clip(0, len(fl.t_gt) - 1)
    dw_true = np.linalg.norm(fl.w_gt[k1, :2] - fl.w_gt[k0, :2])
    return bool(dw_pred > 0.3 and dw_true < 0.25 * dw_pred), float(dw_pred), float(dw_true)


def quat_rotate_inverse(q, v):
    """R(q)^T v for (n,4) Hamilton quaternions (w, x, y, z), body <- NED."""
    w, x, y, z = q.T
    Rm = np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                   np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                   np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)
    return np.einsum("nji,nj->ni", Rm, v)


SX, SY, SK = np.array([1, -1, 1, -1]), np.array([1, -1, -1, 1]), np.array([1, 1, -1, -1])   # PX4 quad-x order


def geometry(fl, P):
    """Torque columns b_i = (-py_i, px_i, km_i): CA_ROTOR* (FD_GEOM 0) or symmetric FD_LX/FD_LY/FD_KM (FD_GEOM 1)."""
    if int(P.get("FD_GEOM", 0)) == 1:
        return np.vstack([-SY * P["FD_LY"], SX * P["FD_LX"], SK * P["FD_KM"]]).astype(float)
    B_ca = getattr(fl, "B_ca", None)            # Flight objects pickled before FD_GEOM existed carry only fl.B
    if B_ca is None:
        fl.B_ca = B_ca = fl.B.copy()
    return B_ca


def residual(fl, P):
    """Torque residual r (n,3) and statistic |r_xy| (n,) exactly as the module computes them."""
    n = len(fl.t)
    J = np.array([[P["FD_IXX"], 0, P["FD_IXZ"]], [0, P["FD_IYY"], 0], [P["FD_IXZ"], 0, P["FD_IZZ"]]])
    dt = np.clip(np.diff(fl.t, prepend=fl.t[0] - 0.004), 1e-4, 0.02)
    dt[0] = 0.004
    a = dt / (P["FD_TAU_MOT"] + dt)
    d = int(np.clip(P.get("FD_DELAY", 0), 0, 16))
    f_del = fl.f_cmd.copy()
    if d > 0:                                         # pure delay of d gyro samples (module: ring buffer, zeros at start)
        f_del[d:], f_del[:d] = fl.f_cmd[:-d], 0.0
    f_hat = np.zeros((n, 4))
    if P.get("FD_TAU_DN", 0.0) > 0:                   # rotor speed lag, asymmetric (up FD_TAU_MOT, down FD_TAU_DN)
        kf, wh = P["FD_KF"], np.zeros(4)
        wt_all = np.sqrt(np.maximum(f_del, 0.0) / kf)
        for k in range(n):
            tau = np.where(wt_all[k] > wh, P["FD_TAU_MOT"], P["FD_TAU_DN"])
            wh = wh + dt[k] / (tau + dt[k]) * (wt_all[k] - wh)
            f_hat[k] = kf * wh * wh
    else:
        fh = np.zeros(4)
        for k in range(n):                            # thrust lag (first order)
            fh += a[k] * (f_del[k] - fh)
            f_hat[k] = fh
    fl.B = geometry(fl, P)
    w = fl.w
    tau = f_hat @ fl.B.T - np.cross(w, w @ J.T)
    tau[:, 2] -= P["FD_GAMMA"] * w[:, 2]
    if P.get("FD_DRAG", 0.0) > 0 and getattr(fl, "v_body", None) is not None:   # rotor drag moment above the centre of mass
        sw = np.sqrt(np.maximum(f_hat, 0.0) / P["FD_KF"]).sum(1)
        tau[:, 0] -= P["FD_DRAG"] * sw * fl.v_body[:, 1]
        tau[:, 1] += P["FD_DRAG"] * sw * fl.v_body[:, 0]
    if P["FD_MATCH"]:                                 # same first-order low-pass as PX4's w_dot
        tf = 1.0 / (2 * np.pi * max(P["IMU_DGYRO_CUTOFF"], 1.0))
        al = dt / (tf + dt)
        y = tau[0].copy()
        for k in range(n):
            y += al[k] * (tau[k] - y)
            tau[k] = y
    r = fl.wdot @ J.T - tau
    # torque still "in flight" through the actuator model: |[B (f_cmd(k-D) - f_hat)]_xy|  (adaptive threshold)
    tf = (f_del - f_hat) @ fl.B.T
    fl._u_inflight = np.hypot(tf[:, 0], tf[:, 1])
    return r, np.hypot(r[:, 0], r[:, 1]), f_hat


def isolate(B, f_hat, r):
    best = (np.inf, -1, 0.0)
    for i in range(4):
        b = B[:, i]
        fi = max(f_hat[i], 0.05)
        d = float(np.clip(-(b @ r) / (fi * (b @ b)), 0.0, 1.5))
        err = np.linalg.norm(r + b * d * fi)
        if err < best[0]:
            best = (err, i, d)
    return best[1], best[2]


def detect(fl, P, r=None, stat=None, f_hat=None):
    """Run the module's state machine.  Returns the list of detections:
    dict(t_detect, motor 1..4, loss, t_classify, type, loss_cls, eta)."""
    if r is None:
        r, stat, f_hat = residual(fl, P)
    thr0, persist = P["FD_THR"], int(np.clip(P["FD_PERSIST"], 1, 32))
    kap = P.get("FD_KAPPA", 0.0)
    u_if = getattr(fl, "_u_inflight", None) if kap > 0 else None
    out, state, count, win = [], 0, 0, np.zeros(3)
    cur = None
    t = fl.t
    t_air = None
    bias_hz = P.get("FD_BIAS_HZ", 0.0)
    bias = np.zeros(3)
    if bias_hz > 0:                                   # slow residual-bias tracker, frozen while a fault is reported
        r = r.copy()
        dt_all = np.clip(np.diff(t, prepend=t[0] - 0.004), 1e-4, 0.02)
    for k in range(len(t)):
        if bias_hz > 0:
            if state == 0 and not fl.landed[k]:
                bias += dt_all[k] / (dt_all[k] + 1 / (2 * np.pi * bias_hz)) * (r[k] - bias)
            elif fl.landed[k]:
                bias[:] = 0
            r[k] = r[k] - bias
            stat = stat.copy() if k == 0 else stat
            stat[k] = np.hypot(r[k, 0], r[k, 1])
        if fl.landed[k]:
            t_air = None
        elif t_air is None:
            t_air = t[k]
        if not (P["FD_EN"] and t_air is not None and t[k] - t_air >= P.get("FD_AIR_T", 0.0)):
            state, count, win = 0, 0, np.zeros(3)
            continue
        s = stat[k]
        thr = thr0 + (kap * u_if[k] if u_if is not None else 0.0)
        if state == 0:
            if s > thr:
                count += 1
                win = win + r[k]
            else:
                count, win = 0, np.zeros(3)
            if count >= persist:
                m, loss = isolate(fl.B, f_hat[k], win / count)
                cur = dict(t_detect=t[k], motor=m + 1, loss=loss, t_classify=None, type=0, loss_cls=None, eta=None)
                out.append(cur)
                state = 1
                c_loss = c_eta = 0.0
                c_n = c_eta_n = toggles = 0
                eta_off = False
                quiet_n, quiet_counted, quiet_since = 0, False, 0.0
            continue
        i = cur["motor"] - 1
        b = fl.B[:, i]
        fi = max(f_hat[k, i], 0.05)
        if s < 0.5 * thr0:
            if quiet_n == 0:
                quiet_since = t[k]
            quiet_n += 1
            if not quiet_counted and t[k] - quiet_since > 0.020:
                toggles += 1
                quiet_counted = True
            if t[k] - quiet_since > P["FD_REARM_T"]:
                state, count, win = 0, 0, np.zeros(3)
                continue
        else:
            quiet_n, quiet_counted = 0, False
        if state == 1:
            c_loss += float(np.clip(-(b @ r[k]) / (fi * (b @ b)), 0.0, 1.5))
            c_n += 1
            if P["FD_RPM_EN"] and fl.esc_age[k] < 0.1:
                w_cmd = np.sqrt(max(f_hat[k, i], 0.0) / P["FD_KF"])
                if w_cmd > 50.0:
                    eta = fl.w_esc[k, i] / w_cmd
                    c_eta += eta
                    c_eta_n += 1
                    if eta < 0.35:
                        eta_off = True
                    elif eta > 0.7 and eta_off:
                        toggles += 1
                        eta_off = False
            if t[k] - cur["t_detect"] > P["FD_CLS_T"]:
                cur["loss_cls"] = c_loss / max(c_n, 1)
                cur["eta"] = c_eta / c_eta_n if c_eta_n else None
                if toggles > 0:
                    cur["type"] = INTERMITTENT
                elif c_eta_n and P.get("FD_RC_RULE", 0) == 1:
                    # IMU says how much thrust is gone, ESC says whether the motor still turns
                    if cur["eta"] < 0.35:
                        cur["type"] = STOP
                    elif cur["loss_cls"] > P["FD_TOT_LOSS"] and cur["eta"] >= P.get("FD_PROP_ETA", 0.7):
                        cur["type"] = PROP
                    else:
                        cur["type"] = PARTIAL
                elif c_eta_n:
                    cur["type"] = STOP if cur["eta"] < 0.35 else PROP if cur["eta"] > 1.05 else PARTIAL
                else:
                    cur["type"] = TOTAL if cur["loss_cls"] > P["FD_TOT_LOSS"] else PARTIAL
                cur["t_classify"] = t[k]
                state = 2
    return out


def validate(fl):
    """Replay with the logged parameters vs the onboard motor_fault_status."""
    ob = fl.onboard
    r, stat, f_hat = residual(fl, fl.params)
    ts = ob["timestamp_sample"] * 1e-6
    k = np.searchsorted(fl.t, ts).clip(0, len(fl.t) - 1)
    ok = np.abs(fl.t[k] - ts) < 1e-6
    r_ob = np.column_stack([ob[f"residual[{j}]"] for j in range(3)])
    err = np.abs(r[k[ok]] - r_ob[ok])
    det = detect(fl, fl.params, r, stat, f_hat)
    st = ob["state"]
    first = np.flatnonzero(np.diff(st.astype(int), prepend=0) > 0)
    onb = [(ts[j], int(ob["motor"][j])) for j in first if st[j] == 1]
    return dict(max_abs_err=float(err.max()), rms_resid=float(np.sqrt((r_ob[ok] ** 2).mean())),
                replay=[(round(d["t_detect"], 4), d["motor"], d["type"]) for d in det], onboard=onb)


def main():
    fl = load(sys.argv[1])
    P = dict(fl.params)
    for kv in sys.argv[2:]:
        k, v = kv.split("=")
        P[k] = float(v)
    if fl.onboard is not None and len(fl.onboard):
        print("validation vs onboard:", validate(fl))
    for d in detect(fl, P):
        lat = (d["t_detect"] - fl.t_inj) * 1e3 if fl.t_inj else float("nan")
        print(f"detect t={d['t_detect']:.3f} (inj {lat:+.0f} ms) motor {d['motor']} loss {d['loss']:.2f} -> "
              f"{NAMES[d['type']]} eta={d['eta']} loss_cls={d['loss_cls']}")
    print(f"injected: motor {fl.inj_motor} type {NAMES.get(fl.inj_type)} severity {fl.inj_sev}")


if __name__ == "__main__":
    main()
