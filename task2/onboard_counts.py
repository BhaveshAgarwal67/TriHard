#!/usr/bin/env python3
"""False alarms and detections as logged ONBOARD (motor_fault_status in each .ulg), not replayed.
  .venv/bin/python task2/onboard_counts.py campaign random_test random_test_before
"""
import sys
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze as A  # noqa: E402
import fdi_replay as R  # noqa: E402

def count(tag):
    runs = A.load_campaign(tag)
    fa, fa_healthy, det, lat, iso, n_inj, mins, stalls = 0, 0, 0, [], [], 0, 0.0, 0
    for meta, fl in runs:
        ob = fl.onboard
        ts = ob["timestamp_sample"] * 1e-6
        st = ob["state"].astype(int)
        rise = np.flatnonzero((np.diff(st, prepend=0) > 0) & (st == 1))
        t_end = fl.t_inj if fl.t_inj is not None else fl.t[-1]
        k_to = np.argmax(~fl.landed)
        armed = fl.t >= fl.t[k_to] + fl.params.get("FD_AIR_T", 0.0)
        ok = (~fl.landed) & armed & (fl.t < t_end) & ~fl.upset
        mins += float(np.sum(np.diff(fl.t, prepend=fl.t[0])[ok])) / 60
        for k in rise:
            kk = min(np.searchsorted(fl.t, ts[k]), len(fl.t) - 1)
            if ts[k] < t_end and not fl.upset[kk]:
                fa += 1
                r_ob = np.column_stack([ob[f"residual[{j}]"] for j in range(3)])
                r_al = np.zeros((len(fl.t), 3))
                ka = np.searchsorted(fl.t, ts).clip(0, len(fl.t) - 1)
                r_al[ka] = r_ob
                stalls += R.sim_stall(fl, ts[k], r_al)[0]
                fa_healthy += meta["phase"] == "healthy"
        if fl.t_inj is not None:
            n_inj += 1
            hit = [k for k in rise if fl.t_inj <= ts[k] <= fl.t_inj + 3.0]
            if hit:
                det += 1
                lat.append((ts[hit[0]] - fl.t_inj) * 1e3)
                iso.append(int(ob["motor"][hit[0]]) == meta["motor"])
    lat = lat or [np.nan]                      # healthy-only flights have no injection
    return dict(det=det, n=n_inj, lat=float(np.mean(lat)), worst=float(np.max(lat)),
                iso=float(np.mean(iso)) if iso else float("nan"), fa=fa,
                fa_healthy=fa_healthy, minutes=mins, fa_min=fa / mins, stalls=stalls, fa_ns_min=(fa - stalls) / mins)


if __name__ == "__main__":
  for tag in sys.argv[1:]:
    c = count(tag)
    det, n_inj, fa, fa_healthy, mins = c["det"], c["n"], c["fa"], c["fa_healthy"], c["minutes"]
    print(f"{tag}: ONBOARD detected {det}/{n_inj}, mean latency {c['lat']:.1f} ms (worst {c['worst']:.0f}), "
          f"isolation {c['iso']:.3f}, false alarms {fa} ({fa_healthy} in the healthy flight) in {mins:.1f} healthy min "
          f"= {fa / mins:.2f} /min; simulator stalls {c['stalls']} -> excl. stalls {c['fa_ns_min']:.2f} /min")
