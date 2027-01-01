#!/usr/bin/env python3
"""Task 2c metrics from a campaign directory (task2/logs/<tag>/*.ulg), using the validated replay of the onboard
detector (task2/fdi_replay.py) so any detector setting can be scored on the same flights.

  .venv/bin/python task2/analyze.py campaign                         # with the parameters logged in each .ulg
  .venv/bin/python task2/analyze.py campaign --set FD_GEOM=0 --set FD_DRAG=0 --label before
  .venv/bin/python task2/analyze.py campaign --sweep --label sweep                # threshold sweep (Pareto: latency vs false alarms)

Metrics (definitions in task2/README.md):
  detection rate   detected within 3 s of the injection / injected
  false alarms     detections while airborne before the injection (all trials) or in the healthy flight, per minute
  latency          t_detect - t_inject (gyro-sample time of the detection vs the .ulg injection marker), ms
  isolation        correct motor / detected;   root cause  correct type / detected (with ESC RPM, and IMU only)
Writes task2/results/<label>/{metrics.json, *.png}.
"""
import argparse
import glob
import json
import os
import pickle
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fdi_replay as R  # noqa: E402

PHASES = ["hover", "forward", "climb", "descent", "yaw"]
FAULTS = ["stop", "prop", "partial", "intermittent"]
WINDOW = 3.0


def load_campaign(tag):
    cache = os.path.join(HERE, "logs", tag, "_flights.pkl")
    files = sorted(glob.glob(os.path.join(HERE, "logs", tag, "*.ulg")))
    if os.path.exists(cache) and os.path.getmtime(cache) > max(os.path.getmtime(f) for f in files):
        return pickle.load(open(cache, "rb"))
    runs = []
    for f in files:
        meta = json.load(open(f[:-4] + ".json"))
        try:
            fl = R.load(f)
        except Exception as e:     # noqa: BLE001
            print("skip", f, e)
            continue
        runs.append((meta, fl))
    pickle.dump(runs, open(cache, "wb"))
    return runs


def score(runs, overrides=None):
    rows, fa, healthy_s = [], [], 0.0
    upsets = []                                       # detections during a non-motor upset (reported separately)
    for meta, fl in runs:
        P = dict(fl.params)
        P.update(overrides or {})
        r, stat, fh = R.residual(fl, P)
        dets = R.detect(fl, P, r, stat, fh)
        air = ~fl.landed
        t_end = fl.t_inj if fl.t_inj is not None else fl.t[-1]
        k_to = np.argmax(air)                         # airborne time before the fault = healthy exposure
        up = fl.upset if fl.upset is not None else np.zeros(len(fl.t), bool)
        armed = fl.t >= fl.t[k_to] + P.get("FD_AIR_T", 0.0)      # detector active
        healthy_s += float(np.sum(np.diff(fl.t, prepend=fl.t[0])[air & armed & (fl.t < t_end) & ~up]))
        for d in dets:
            if d["t_detect"] < t_end:
                k = np.searchsorted(fl.t, d["t_detect"])
                (upsets if up[k] else fa).append(dict(run=meta["name"], phase=meta["phase"], t=d["t_detect"] - fl.t[k_to],
                                                      stall=R.sim_stall(fl, d["t_detect"], r)[0]))
        if fl.t_inj is None:
            continue
        hit = [d for d in dets if fl.t_inj <= d["t_detect"] <= fl.t_inj + WINDOW]
        d = hit[0] if hit else None
        rpm_type = d["type"] if d else None
        # IMU-only root cause on the same detection
        imu_type = None
        if d:
            Pi = dict(P, FD_RPM_EN=0)
            di = [x for x in R.detect(fl, Pi, r, stat, fh) if abs(x["t_detect"] - d["t_detect"]) < 1e-6]
            imu_type = di[0]["type"] if di else None
        rows.append(dict(name=meta["name"], phase=meta["phase"], fault=meta["fault"], motor=meta["motor"],
                         severity=meta["severity"], detected=d is not None,
                         latency_ms=(d["t_detect"] - fl.t_inj) * 1e3 if d else None,
                         motor_est=d["motor"] if d else None, type_est=rpm_type, type_imu=imu_type,
                         loss_cls=d["loss_cls"] if d else None, eta=d["eta"] if d else None,
                         cls_latency_ms=(d["t_classify"] - fl.t_inj) * 1e3 if d and d["t_classify"] else None))
    score.upsets = upsets
    return rows, fa, healthy_s


def summarize(rows, fa, healthy_s):
    det = [r for r in rows if r["detected"]]
    code = {"stop": 1, "prop": 2, "partial": 3, "intermittent": 4}
    imu_ok = lambda r: (r["type_imu"] == code[r["fault"]] or (r["fault"] in ("stop", "prop") and r["type_imu"] == 5))
    lat = np.array([r["latency_ms"] for r in det]) if det else np.array([np.nan])
    S = dict(n_injected=len(rows), n_detected=len(det), detection_rate=len(det) / max(len(rows), 1),
             latency_mean_ms=float(np.mean(lat)), latency_median_ms=float(np.median(lat)),
             latency_worst_ms=float(np.max(lat)),
             isolation_accuracy=float(np.mean([r["motor_est"] == r["motor"] for r in det])) if det else None,
             root_cause_accuracy_rpm=float(np.mean([r["type_est"] == code[r["fault"]] for r in det])) if det else None,
             root_cause_accuracy_imu_only=float(np.mean([imu_ok(r) for r in det])) if det else None,
             healthy_minutes=healthy_s / 60, false_alarms=len(fa), false_alarms_per_min=len(fa) / max(healthy_s / 60, 1e-9))
    # simulator actuation stalls (fdi_replay.sim_stall, ground-truth label): reported separately, never hidden
    ns = [f for f in fa if not f.get("stall")]
    S.update(sim_stalls=len(fa) - len(ns), false_alarms_excl_stalls=len(ns),
             false_alarms_excl_stalls_per_min=len(ns) / max(healthy_s / 60, 1e-9))
    S["by_phase"] = {}
    for ph in PHASES:
        rr = [r for r in rows if r["phase"] == ph]
        dd = [r["latency_ms"] for r in rr if r["detected"]]
        S["by_phase"][ph] = dict(n=len(rr), detection_rate=len(dd) / max(len(rr), 1),
                                 latency_mean_ms=float(np.mean(dd)) if dd else None,
                                 latency_worst_ms=float(np.max(dd)) if dd else None,
                                 false_alarms=sum(1 for f in fa if f["phase"] == ph))
    S["by_fault"] = {}
    for fm in FAULTS:
        rr = [r for r in rows if r["fault"] == fm]
        dd = [r for r in rr if r["detected"]]
        S["by_fault"][fm] = dict(n=len(rr), detection_rate=len(dd) / max(len(rr), 1),
                                 latency_mean_ms=float(np.mean([r["latency_ms"] for r in dd])) if dd else None,
                                 latency_worst_ms=float(np.max([r["latency_ms"] for r in dd])) if dd else None,
                                 isolation=float(np.mean([r["motor_est"] == r["motor"] for r in dd])) if dd else None,
                                 root_cause_rpm=float(np.mean([r["type_est"] == code[fm] for r in dd])) if dd else None,
                                 root_cause_imu=float(np.mean([imu_ok(r) for r in dd])) if dd else None)
    return S


def plots(rows, fa, S, out, label):
    os.makedirs(out, exist_ok=True)
    # latency vs flight phase
    fig, ax = plt.subplots(figsize=(10, 5))
    for j, fm in enumerate(FAULTS):
        for i, ph in enumerate(PHASES):
            v = [r["latency_ms"] for r in rows if r["phase"] == ph and r["fault"] == fm and r["detected"]]
            ax.scatter(np.full(len(v), i + (j - 1.5) * 0.15), v, s=28, color=f"C{j}", label=fm if i == 0 else None)
    for i, ph in enumerate(PHASES):
        v = [r["latency_ms"] for r in rows if r["phase"] == ph and r["detected"]]
        if v:
            ax.plot([i - 0.35, i + 0.35], [np.mean(v)] * 2, "k-", lw=2)
        miss = sum(1 for r in rows if r["phase"] == ph and not r["detected"])
        ax.text(i, ax.get_ylim()[1] * 0.97 if v else 1, f"missed {miss}\nFA {S['by_phase'][ph]['false_alarms']}",
                ha="center", va="top", fontsize=8)
    ax.set_xticks(range(len(PHASES)), PHASES)
    ax.set_ylabel("detection latency [ms]  (injection marker -> detection)")
    ax.set_title(f"Detection latency vs flight phase ({label}); black bar = mean")
    ax.grid(alpha=0.3)
    ax.legend(title="fault model", loc="lower right", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "latency_vs_phase.png"), dpi=110)
    plt.close(fig)
    # partial faults: latency vs remaining thrust
    pr = [r for r in rows if r["fault"] == "partial" and r["detected"]]
    if pr:
        fig, ax = plt.subplots(figsize=(7, 4.5))
        for i, ph in enumerate(PHASES):
            q = [r for r in pr if r["phase"] == ph]
            ax.scatter([r["severity"] for r in q], [r["latency_ms"] for r in q], color=f"C{i}", label=ph)
        ax.set_xlabel("remaining thrust fraction s of the weak motor")
        ax.set_ylabel("detection latency [ms]")
        ax.set_title(f"Partial loss: latency vs severity ({label})")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(out, "partial_latency_vs_severity.png"), dpi=110)
    plt.close(fig)
    # confusion matrices
    fig, ax = plt.subplots(1, 3, figsize=(17, 5))
    M = np.zeros((4, 5), int)
    for r in rows:
        M[r["motor"] - 1, (r["motor_est"] - 1) if r["detected"] else 4] += 1
    _mat(ax[0], M, [f"motor {i}" for i in range(1, 5)], [f"{i}" for i in range(1, 5)] + ["missed"],
         "Isolation: injected motor vs isolated motor", "isolated motor")
    names = ["stop", "prop", "partial", "intermittent"]
    pred = ["stop", "prop", "partial", "intermitt.", "total(IMU)", "missed"]
    for a_, key, ttl in ((ax[1], "type_est", "Root cause with ESC RPM"), (ax[2], "type_imu", "Root cause, IMU only")):
        C = np.zeros((4, 6), int)
        for r in rows:
            c = 5 if not r["detected"] else (r[key] - 1 if r[key] else 5)
            C[names.index(r["fault"]), c] += 1
        _mat(a_, C, names, pred, ttl, "classified as")
    fig.suptitle(f"Confusion matrices ({label})")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "confusion.png"), dpi=110)
    plt.close(fig)


def _mat(ax, M, rl, cl, title, xl):
    ax.imshow(M, cmap="Blues")
    for i in range(M.shape[0]):
        for j in range(M.shape[1]):
            ax.text(j, i, M[i, j], ha="center", va="center", color="w" if M[i, j] > M.max() / 2 else "k")
    ax.set_xticks(range(len(cl)), cl, rotation=30)
    ax.set_yticks(range(len(rl)), rl)
    ax.set_xlabel(xl)
    ax.set_ylabel("injected")
    ax.set_title(title)


def sweep(runs, base, out):
    """Pareto: detection latency vs false alarms over threshold and persistence (model settings fixed)."""
    pts = []
    for persist in (1, 2, 3, 5):
        for thr in (0.03, 0.05, 0.08, 0.1, 0.15, 0.2, 0.3, 0.5, 0.8):
            rows, fa, hs = score(runs, dict(base, FD_THR=thr, FD_PERSIST=persist))
            S = summarize(rows, fa, hs)
            pts.append(dict(thr=thr, persist=persist, fa_per_min=S["false_alarms_per_min"], fa=S["false_alarms"],
                            fa_ns_per_min=S["false_alarms_excl_stalls_per_min"],
                            lat=S["latency_mean_ms"], worst=S["latency_worst_ms"], det=S["detection_rate"],
                            iso=S["isolation_accuracy"]))
            print(f"persist {persist} thr {thr:5.2f}: det {S['detection_rate']:.2f} lat {S['latency_mean_ms']:6.1f} "
                  f"worst {S['latency_worst_ms']:6.1f} FA {S['false_alarms']} ({S['false_alarms_per_min']:.3f}/min, "
                  f"excl. stalls {S['false_alarms_excl_stalls_per_min']:.3f}/min) "
                  f"iso {S['isolation_accuracy']}", flush=True)
    fig, ax = plt.subplots(figsize=(8, 5.5))
    for persist in (1, 2, 3, 5):
        p = [q for q in pts if q["persist"] == persist]
        ax.plot([q["fa_per_min"] for q in p], [q["lat"] for q in p], "o-", label=f"persist {persist}")
        for q in p:
            ax.annotate(f"{q['thr']}", (q["fa_per_min"], q["lat"]), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax.set_xscale("symlog", linthresh=0.01)
    ax.set_xlabel("false alarms per minute of healthy flight")
    ax.set_ylabel("mean detection latency [ms]")
    ax.set_title("Threshold / persistence trade-off (labels = FD_THR in N m)")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out, "pareto_threshold.png"), dpi=110)
    json.dump(pts, open(os.path.join(out, "sweep.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--label", default=None)
    ap.add_argument("--sweep", action="store_true")
    a = ap.parse_args()
    ov = {k: float(v) for k, v in (s.split("=") for s in a.set)}
    label = a.label or a.tag
    out = os.path.join(HERE, "results", label)
    os.makedirs(out, exist_ok=True)
    runs = load_campaign(a.tag)
    if a.sweep:
        sweep(runs, ov, out)
        return
    rows, fa, hs = score(runs, ov)
    S = summarize(rows, fa, hs)
    S["overrides"] = ov
    S["detections_during_upsets"] = score.upsets
    json.dump(dict(summary=S, trials=rows, false_alarms=fa), open(os.path.join(out, "metrics.json"), "w"), indent=1,
              default=float)
    plots(rows, fa, S, out, label)
    print(json.dumps({k: v for k, v in S.items() if not k.startswith("by_")}, indent=1))
    for k in ("by_phase", "by_fault"):
        for n, v in S[k].items():
            print(k, n, {a_: (round(b, 3) if isinstance(b, float) else b) for a_, b in v.items()})
    for f in fa:
        print("false alarm:", f)
    for r in rows:
        if not r["detected"] or r["motor_est"] != r["motor"]:
            print("miss/misisolated:", r)


if __name__ == "__main__":
    main()
