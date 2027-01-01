#!/usr/bin/env python3
"""Task 1d baseline benchmark: one-command reproduction of every Task 1 plot and table.

  cd task1 && ../.venv/bin/python run_benchmark.py          (about 1-2 min; writes results/)

Scenario: X2 hovers at 3 m, rotor 1 (rear-right) stops completely at t = 3 s, simulation to t = 15 s.
Before detection every case flies the stock 4-rotor controller; after the detector fires it switches to the
fault-tolerant controller under test.  Same KPIs for every case (definitions in kpis()).
"""
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import equilibrium
from controllers import RelaxedHoverLQR, StockPD, YawFreePD
from detector import ResidualDetector
from model import load_params
from sim import QuadSim

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
P_REF = np.array([0.0, 0.0, 3.0])
CONTROLLERS = {"stock": None, "yawfree": YawFreePD, "lqr": RelaxedHoverLQR}
LABELS = {"stock": StockPD.name, "yawfree": YawFreePD.name, "lqr": RelaxedHoverLQR.name}


def run_case(ctrl="lqr", failed=0, t_fail=3.0, t_end=15.0, detection="residual", delay=0.0,
             loss=1.0, gyro_noise=0.003, seed=0, ctrl_kwargs=None, sim_overrides=None, p_ref_fn=None,
             det_kwargs=None, estimator=None, est_kwargs=None, **param_overrides):
    """detection: 'residual' (our detector) or 'ideal' (switch exactly `delay` s after the fault).
    param_overrides change the model for both plant and controller; sim_overrides change only the plant
    (model mismatch).  p_ref_fn(t) optionally replaces the fixed hover setpoint.
    estimator: None = controllers and detector use the true state (+ gyro noise); 'gravity', 'velocity' or
    'velocity+lever' = they use estimator.Estimator on simulated IMU/mag/GPS (task1/estimator.py)."""
    p = load_params(**param_overrides)
    sim = QuadSim(load_params(**param_overrides, **(sim_overrides or {})), gyro_noise=gyro_noise, seed=seed)
    sim.reset(pos=P_REF)
    nominal = StockPD(p)
    det = ResidualDetector(p, sim.dt, **(det_kwargs or {}))
    res_max_healthy = 0.0
    active, switched, t_det, rotor_det = nominal, None, np.nan, -1
    L = {k: [] for k in ("t", "pos", "R", "w", "f", "fcmd", "res", "R_hat")}
    if estimator is not None:
        from estimator import Estimator, Sensors
        sens = Sensors(sim, seed=seed + 1)
        est = Estimator(sim, sens, mode=estimator, **(est_kwargs or {}))
    f_cmd = np.full(4, p.m * p.g / 4)
    while sim.t < t_end:
        if sim.t >= t_fail:
            sim.health[failed] = 1.0 - loss
        s = dict(pos=sim.pos, vel=sim.vel, R=sim.R, omega=sim.gyro()) if estimator is None else est.update(sens.read())
        d = det.update(sim.t, s["omega"], f_cmd)
        if switched is None and CONTROLLERS[ctrl] is not None:
            fire = None
            if detection == "residual" and d is not None:
                fire = d[1]
            elif detection == "ideal" and sim.t >= t_fail + delay:
                fire = failed
            if fire is not None:
                t_det, rotor_det = sim.t, fire
                active = switched = CONTROLLERS[ctrl](p, fire, **(ctrl_kwargs or {}))
        if detection == "residual" and d is not None and np.isnan(t_det):
            t_det, rotor_det = d[0], d[1]      # stock controller: record detection, keep flying stock
        if sim.t < t_fail and hasattr(det, "res"):
            res_max_healthy = max(res_max_healthy, np.linalg.norm(det.res[:2]))
        f_cmd = active(s, P_REF if p_ref_fn is None else p_ref_fn(sim.t))
        f = sim.step(f_cmd)
        L["t"].append(sim.t); L["pos"].append(sim.pos); L["R"].append(sim.R); L["w"].append(sim.omega)
        L["R_hat"].append(s["R"])
        L["f"].append(f.copy()); L["fcmd"].append(np.clip(f_cmd, 0, p.f_max)); L["res"].append(getattr(det, "res", np.zeros(3)))
    L = {k: np.array(v) for k, v in L.items()}
    L.update(t_fail=t_fail, t_det=t_det, rotor_det=rotor_det, failed=failed, ctrl=ctrl, p=p,
             res_max_healthy=res_max_healthy, loss_est=(det.detected[2] if det.detected else np.nan))
    L["kpi"] = kpis(L)
    return L


def kpis(L, recover_tol=0.5):
    """KPIs, all measured from the fault time t_f:
    alt_loss     = z(t_f) - min_{t>=t_f} z                                  [m]
    max_tilt     = max_{t>=t_f} acos(e3 . z_B)                              [deg]
    drift        = max_{t>=t_f} |p_xy(t) - p_xy(t_f)|                       [m]
    t_recover    = first time after which |p - p_ref| < 0.5 m for the rest of the run, minus t_f   [s]
    spin         = mean |w| over the last 2 s                               [rad/s]
    crashed      = CoM below 0.1 m or z_B pointing down at any time after t_f
    t_detect     = detection time - t_f                                     [ms]
    sat          = fraction of post-fault samples with any live rotor at 0 or f_max
    """
    t, pos, R = L["t"], L["pos"], L["R"]
    i0 = np.searchsorted(t, L["t_fail"])
    if i0 >= len(t):  # healthy run, no fault injected
        return dict(false_alarm=not np.isnan(L["t_det"]), t_alarm=L["t_det"])
    zb_up = R[:, 2, 2]
    tilt = np.degrees(np.arccos(np.clip(zb_up, -1, 1)))
    crashed = bool((pos[i0:, 2] < 0.1).any() or (zb_up[i0:] < 0).any())
    err = np.linalg.norm(pos - P_REF, axis=1)
    bad = np.flatnonzero(err[i0:] >= recover_tol)
    if crashed or (bad.size and bad[-1] == len(err) - i0 - 1):
        t_rec = np.nan
    else:
        t_rec = 0.0 if not bad.size else t[i0 + bad[-1] + 1] - L["t_fail"]
    live = [i for i in range(4) if i != L["failed"]]
    fc = L["fcmd"][i0:, live]
    p = L["p"]
    last = t >= t[-1] - 2.0
    return dict(
        alt_loss=pos[i0, 2] - pos[i0:, 2].min(),
        max_tilt=tilt[i0:].max(),
        drift=np.linalg.norm(pos[i0:, :2] - pos[i0, :2], axis=1).max(),
        t_recover=t_rec,
        spin=np.linalg.norm(L["w"][last], axis=1).mean(),
        crashed=crashed,
        t_detect_ms=(L["t_det"] - L["t_fail"]) * 1e3,
        rotor_detected=L["rotor_det"] + 1,
        sat=float(((fc <= 1e-3) | (fc >= p.f_max - 1e-3)).any(axis=1).mean()),
    )


def fmt_kpi(k):
    return (f"alt loss {k['alt_loss']:5.2f} m | tilt {k['max_tilt']:6.1f} deg | drift {k['drift']:5.2f} m | "
            f"recover {k['t_recover']:5.2f} s | spin {k['spin']:5.1f} rad/s | detect {k['t_detect_ms']:5.0f} ms "
            f"(rotor {k['rotor_detected']}) | sat {100 * k['sat']:4.0f}% | {'CRASH' if k['crashed'] else 'ok'}")


def euler_zyx(R):
    roll = np.degrees(np.arctan2(R[:, 2, 1], R[:, 2, 2]))
    pitch = np.degrees(np.arcsin(np.clip(-R[:, 2, 0], -1, 1)))
    yaw = np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    return roll, pitch, yaw


def plot_timeseries(L, path, window=(1.0, None)):
    t = L["t"]
    sel = (t >= window[0]) & (t <= (window[1] or t[-1]))
    t, pos, R, w, f = t[sel], L["pos"][sel], L["R"][sel], L["w"][sel], L["f"][sel]
    roll, pitch, yaw = euler_zyx(R)
    tilt = np.degrees(np.arccos(np.clip(R[:, 2, 2], -1, 1)))
    fig, ax = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
    for i, n in enumerate(("x", "y", "z")):
        ax[0].plot(t, pos[:, i], label=f"{n} [m]")
    ax[0].plot(t, np.full_like(t, P_REF[2]), "k:", lw=1, label="z ref")
    ax[0].set_ylabel("CoM position [m]")
    ax[1].plot(t, roll, label="roll", lw=0.8)
    ax[1].plot(t, pitch, label="pitch", lw=0.8)
    ax[1].plot(t, tilt, "k", label="tilt = angle(z_B, up)")
    ax2 = ax[1].twinx()
    ax2.plot(t, yaw, color="tab:green", alpha=0.35, lw=0.6)
    ax2.set_ylabel("yaw [deg] (green, wraps)", color="tab:green")
    ax[1].set_ylabel("attitude [deg]")
    for i, n in enumerate(("p", "q", "r")):
        ax[2].plot(t, w[:, i], label=f"{n} (body {'xyz'[i]})")
    ax[2].axhline(np.radians(2000), color="r", ls="--", lw=0.8, label="gyro limit 2000 deg/s")
    ax[2].set_ylabel("body rate [rad/s]")
    for i in range(4):
        ax[3].plot(t, f[:, i], label=f"rotor {i + 1}")
    ax[3].axhline(L["p"].f_max, color="k", ls=":", lw=0.8)
    ax[3].set_ylabel("rotor thrust (actual) [N]")
    ax[3].set_xlabel("time [s]")
    for a in ax:
        a.axvline(L["t_fail"], color="r", ls="--", lw=1)
        if not np.isnan(L["t_det"]):
            a.axvline(L["t_det"], color="m", ls=":", lw=1)
        a.grid(alpha=0.3)
        a.legend(loc="upper left", fontsize=8, ncol=2)
    k = L["kpi"]
    fig.suptitle(f"{LABELS[L['ctrl']]} - rotor {L['failed'] + 1} fails at t={L['t_fail']} s (red), "
                 f"detected at +{k['t_detect_ms']:.0f} ms (magenta)\n{fmt_kpi(k)}", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def plot_compare(runs, path):
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    for c, L in runs.items():
        t = L["t"]
        tilt = np.degrees(np.arccos(np.clip(L["R"][:, 2, 2], -1, 1)))
        ax[0, 0].plot(t, L["pos"][:, 2], label=LABELS[c])
        ax[0, 1].plot(t, np.linalg.norm(L["pos"][:, :2], axis=1), label=LABELS[c])
        ax[1, 0].plot(t, tilt, label=LABELS[c], lw=0.8)
        ax[1, 1].plot(L["pos"][:, 0], L["pos"][:, 1], label=LABELS[c], lw=0.8)
    ax[0, 0].set(ylabel="altitude [m]", xlabel="time [s]", title="Altitude")
    ax[0, 1].set(ylabel="horizontal distance from setpoint [m]", xlabel="time [s]", title="Horizontal drift")
    ax[0, 1].set_yscale("symlog", linthresh=0.1)
    ax[1, 0].set(ylabel="tilt [deg]", xlabel="time [s]", title="Tilt of z_B from vertical")
    ax[1, 1].set(xlabel="x [m]", ylabel="y [m]", title="Ground track (top view)")
    ax[1, 1].set_aspect("equal", "datalim")
    for a in ax.flat:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    for a in (ax[0, 0], ax[0, 1], ax[1, 0]):
        a.axvline(3.0, color="r", ls="--", lw=1)
    fig.suptitle("Rotor 1 complete stop at t = 3 s: stock vs yaw-free PD vs relaxed-hover LQR")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def write_table(rows, name):
    keys = list(rows[0].keys())
    with open(os.path.join(OUT, name + ".csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(OUT, name + ".md"), "w") as fh:
        fh.write("| " + " | ".join(keys) + " |\n|" + "---|" * len(keys) + "\n")
        for r in rows:
            fh.write("| " + " | ".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in r.values()) + " |\n")


def kpi_row(label, k, **extra):
    return dict(case=label, **extra, alt_loss_m=k["alt_loss"], max_tilt_deg=k["max_tilt"], drift_m=k["drift"],
                t_recover_s=k["t_recover"], spin_rad_s=k["spin"], detect_ms=k["t_detect_ms"],
                rotor_detected=k["rotor_detected"], saturated_pct=100 * k["sat"], crashed=k["crashed"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="only the three main cases, no sweeps")
    ap.add_argument("--estimation", action="store_true", help="only the state-estimation study (H6)")
    a = ap.parse_args()
    if a.estimation:
        os.makedirs(OUT, exist_ok=True)
        estimation_study()
        return
    os.makedirs(OUT, exist_ok=True)
    equilibrium.main()

    print("\n== main comparison: rotor 1 complete stop at 3 s, residual detector ==")
    runs, rows = {}, []
    for c in CONTROLLERS:
        runs[c] = run_case(c)
        print(f"{c:8s}", fmt_kpi(runs[c]["kpi"]))
        plot_timeseries(runs[c], os.path.join(OUT, f"timeseries_{c}.png"))
        plot_timeseries(runs[c], os.path.join(OUT, f"timeseries_{c}_zoom.png"), window=(2.8, 4.5))
        rows.append(kpi_row(LABELS[c], runs[c]["kpi"]))
    write_table(rows, "kpi_main")
    plot_compare(runs, os.path.join(OUT, "compare.png"))
    plot_detector(runs["lqr"], os.path.join(OUT, "detector_residual.png"))
    if a.quick:
        return

    print("\n== H1: which rotor fails does not matter (detector isolation + LQR per failed rotor) ==")
    rows = []
    for i in range(4):
        L = run_case("lqr", failed=i)
        print(f"rotor {i + 1}", fmt_kpi(L["kpi"]))
        rows.append(kpi_row(f"lqr, rotor {i + 1} fails", L["kpi"]))
    write_table(rows, "kpi_per_rotor")

    print("\n== H2: detection latency budget (ideal detector with a fixed delay) ==")
    delays = [0, 25, 50, 100, 150, 200, 300, 400, 600]
    sweep = {c: [run_case(c, detection="ideal", delay=d / 1e3)["kpi"] for d in delays] for c in ("yawfree", "lqr")}
    rows = [kpi_row(LABELS[c], k, delay_ms=d) for c in sweep for d, k in zip(delays, sweep[c])]
    write_table(rows, "kpi_delay_sweep")
    for r in rows:
        print(f"{r['case'][:10]:10s} delay {r['delay_ms']:4d} ms: alt loss {r['alt_loss_m']:5.2f} m, "
              f"tilt {r['max_tilt_deg']:5.1f}, drift {r['drift_m']:6.2f} m, crash {r['crashed']}")
    plot_delay_sweep(delays, sweep, os.path.join(OUT, "delay_sweep.png"))

    print("\n== H3: choice of thrust ratio rho for the LQR equilibrium ==")
    rows = []
    for rho in (0.25, 0.5, 0.75, 1.0):
        k = run_case("lqr", ctrl_kwargs=dict(rho=rho))["kpi"]
        print(f"rho {rho:4.2f}", fmt_kpi(k))
        rows.append(kpi_row("lqr", k, rho=rho))
    write_table(rows, "kpi_rho_sweep")

    print("\n== H4: robustness to model mismatch (controller designed for nominal model) ==")
    rows = []
    cases = [("nominal", {}), ("gamma x0.5", dict(gamma=3.75e-3)), ("gamma x2", dict(gamma=1.5e-2)),
             ("mass +15%", dict(m=1.325 * 1.15)), ("motor lag 60 ms (designed 30)", dict(tau_motor=0.06)),
             ("gyro noise x5", None)]
    for label, ov in cases:
        if ov is None:
            k = run_case("lqr", gyro_noise=0.015)["kpi"]
        else:
            k = run_case("lqr", sim_overrides=ov)["kpi"]
        print(f"{label:30s}", fmt_kpi(k))
        rows.append(kpi_row("lqr", k, mismatch=label))
    write_table(rows, "kpi_mismatch")

    print("\n== H5: detector false alarms in healthy flight (2 m position steps) & partial-loss detection ==")
    step = lambda t: P_REF + (np.array([2.0, -2.0, 1.0]) if (t % 6) > 3 else 0)
    rows = []
    for noise in (0.003, 0.01, 0.03):
        for thr in (0.1, 0.2, 0.4):
            fa = [run_case("lqr", t_fail=1e9, t_end=30.0, gyro_noise=noise, seed=s, p_ref_fn=step,
                           det_kwargs=dict(threshold=thr)) for s in range(3)]
            det = [run_case("lqr", loss=0.5, gyro_noise=noise, det_kwargs=dict(threshold=thr), seed=s)
                   for s in range(3)]
            row = dict(gyro_noise_rad_s=noise, threshold_Nm=thr,
                       false_alarms_per_90s=sum(L["kpi"]["false_alarm"] for L in fa),
                       max_healthy_residual_Nm=max(L["res_max_healthy"] for L in fa),
                       partial50_detect_ms=np.nanmean([L["kpi"]["t_detect_ms"] for L in det]),
                       partial50_isolation_ok=sum(L["kpi"]["rotor_detected"] == 1 for L in det),
                       partial50_loss_estimate=np.nanmean([L["loss_est"] for L in det]))
            rows.append(row)
            print(row)
    write_table(rows, "detector_tuning")
    estimation_study()
    print("\nall results in", OUT)


def estimation_study(t_end=25.0):
    """H6: the controllers fly on an estimate (task1/estimator.py) instead of the true state."""
    from estimator import attitude_error_deg
    print("\n== H6: state estimation in the spin (controllers on estimated state) ==")
    modes = [(None, "true state"), ("gravity", "gravity-referenced (Mahony)"), ("velocity", "velocity-aided"),
             ("velocity+lever", "velocity-aided + lever arm")]
    rows, curves = [], {}
    for gamma, rotors in ((7.5e-3, range(4)), (4e-3, [0])):
        for i in rotors:
            for mode, label in modes:
                L = run_case("lqr", failed=i, estimator=mode, t_end=t_end, gamma=gamma)
                i0 = np.searchsorted(L["t"], L["t_fail"])
                tilt, _ = attitude_error_deg(L["R_hat"][i0:], L["R"][i0:])
                last = L["t"][i0:] >= t_end - 5
                k = L["kpi"]
                rows.append(kpi_row(f"lqr, rotor {i + 1}", k, gamma=gamma, estimator=label,
                                    est_tilt_err_max_deg=tilt.max(), est_tilt_err_last5s_deg=tilt[last].mean()))
                print(f"gamma {gamma} rotor {i + 1} {label:28s}", fmt_kpi(k), f"| tilt error max {tilt.max():4.1f}, "
                      f"last 5 s {tilt[last].mean():4.1f} deg", flush=True)
                if i == 0 and mode is not None:
                    curves[(gamma, label)] = (L["t"][i0:] - L["t_fail"], tilt)
    write_table(rows, "kpi_estimation")
    print("\n-- 60 s runs, rotor 1: does the tilt error level off? (mean over the 2 s before each time) --")
    for mode, kw in (("gravity", {}), ("gravity", dict(k_bias=0)), ("velocity+lever", {}),
                     ("velocity+lever", dict(k_bias_vel=0))):
        L = run_case("lqr", failed=0, estimator=mode, t_end=63.0, est_kwargs=kw)
        i0 = np.searchsorted(L["t"], L["t_fail"])
        tilt, _ = attitude_error_deg(L["R_hat"][i0:], L["R"][i0:])
        t = L["t"][i0:] - L["t_fail"]
        print(mode, kw, " ".join(f"{s_}s:{tilt[(t > s_ - 2) & (t < s_)].mean():.1f}" for s_ in (10, 20, 30, 40, 50, 60)),
              "| crash" if L["kpi"]["crashed"] else "| ok", flush=True)
    fig, ax = plt.subplots(1, 2, figsize=(12, 4), sharey=True)
    for a_, gamma in zip(ax, (7.5e-3, 4e-3)):
        for (g, label), (t, e) in curves.items():
            if g == gamma:
                a_.plot(t, e, lw=0.8, label=label)
        a_.set_title(f"rotor 1 fails, yaw damping {gamma} N m s")
        a_.set_xlabel("time after the failure [s]")
        a_.grid(alpha=0.3)
    ax[0].set_ylabel("tilt estimation error [deg]")
    ax[0].legend()
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "estimation_tilt_error.png"), dpi=110)
    plt.close(fig)


def plot_detector(L, path):
    t, res = L["t"], L["res"]
    sel = (t > L["t_fail"] - 0.3) & (t < L["t_fail"] + 0.3)
    fig, ax = plt.subplots(figsize=(10, 4))
    for i, n in enumerate(("x", "y", "z")):
        ax.plot((t[sel] - L["t_fail"]) * 1e3, res[sel, i], label=f"torque residual {n}")
    ax.plot((t[sel] - L["t_fail"]) * 1e3, np.linalg.norm(res[sel, :2], axis=1), "k", lw=1.5, label="|r_xy|")
    ax.axhline(0.2, color="r", ls="--", lw=1, label="threshold 0.2 N m")
    ax.axvline(0, color="r", lw=1)
    ax.axvline((L["t_det"] - L["t_fail"]) * 1e3, color="m", ls=":", label="declared")
    b = L["p"].B[1:3, 0] * (-L["p"].m * L["p"].g / 4)
    ax.scatter([150, 150], b, marker="x", color="k", zorder=3, label="predicted -f1*b1 (x, y)")
    ax.set(xlabel="time since fault [ms]", ylabel="residual [N m]",
           title=f"Torque residual detector, rotor 1 stop: declared rotor {L['rotor_det'] + 1} "
                 f"after {(L['t_det'] - L['t_fail']) * 1e3:.0f} ms")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def plot_delay_sweep(delays, sweep, path):
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    for c, ks in sweep.items():
        crash = np.array([k["crashed"] for k in ks])
        for a, key, yl in zip(ax, ("alt_loss", "max_tilt", "drift"),
                              ("altitude loss [m]", "max tilt [deg]", "max horizontal drift [m]")):
            y = np.array([k[key] for k in ks])
            a.plot(delays, y, "o-", label=LABELS[c])
            a.plot(np.array(delays)[crash], y[crash], "rx", ms=10, mew=2)
            a.set(xlabel="detection delay [ms]", ylabel=yl)
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    ax[0].set_title("red x = crash")
    fig.suptitle("Sensitivity to detection delay (rotor 1 stop at 3 m hover)")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


if __name__ == "__main__":
    main()
