#!/usr/bin/env python3
"""Detection latency measured from the PHYSICAL fault onset, not from the injection marker.
The marker and the fault travel separate paths (MAVLink to PX4; gz-transport to the injector in the gz bridge), and Gazebo
sometimes applies the fault tens of ms after the marker.  Onset = first ground-truth sample after the marker where the
roll/pitch rate leaves its trend over the previous 40 ms by more than 0.05 rad/s.  Detection = onboard motor_fault_status.
  .venv/bin/python task2/onset_latency.py campaign
"""
import glob
import json
import os
import sys

import numpy as np
from pyulog import ULog

HERE = os.path.dirname(os.path.abspath(__file__))
out = {}
for tag in sys.argv[1:]:
    rows = []
    for f in sorted(glob.glob(os.path.join(HERE, "logs", tag, "*.ulg"))):
        meta = json.load(open(f[:-4] + ".json"))
        if meta["fault"] == "none":
            continue
        u = ULog(f, ["vehicle_angular_velocity_groundtruth", "vehicle_command", "motor_fault_status"])
        T = {d.name: d.data for d in u.data_list}
        vc = T["vehicle_command"]
        t_inj = vc["timestamp"][(vc["command"] == 31010) & (vc["param1"] == 1)][0] * 1e-6
        g = T["vehicle_angular_velocity_groundtruth"]
        tg = g["timestamp"] * 1e-6
        w = np.column_stack([g["xyz[0]"], g["xyz[1]"]])
        k0 = np.searchsorted(tg, t_inj)
        pre = (tg > t_inj - 0.04) & (tg <= t_inj)
        A = np.column_stack([tg[pre] - t_inj, np.ones(pre.sum())])
        coef = [np.linalg.lstsq(A, w[pre, j], rcond=None)[0] for j in range(2)]
        seg = slice(k0, k0 + 400)
        pred = np.column_stack([coef[j][0] * (tg[seg] - t_inj) + coef[j][1] for j in range(2)])
        dev = np.abs(w[seg] - pred).max(axis=1)
        k = np.argmax(dev > 0.05)
        t_on = tg[k0 + k]
        s = T["motor_fault_status"]
        ts = s["timestamp_sample"] * 1e-6
        st = s["state"].astype(int)
        rise = np.flatnonzero((np.diff(st, prepend=0) > 0) & (st == 1) & (ts >= t_inj) & (ts <= t_inj + 3))
        if not len(rise):
            continue
        t_det = ts[rise[0]]
        rows.append(dict(name=meta["name"], phase=meta["phase"], fault=meta["fault"],
                         delivery_ms=(t_on - t_inj) * 1e3, lat_marker_ms=(t_det - t_inj) * 1e3, lat_onset_ms=(t_det - t_on) * 1e3))
    out[tag] = rows
    d = np.array([r["delivery_ms"] for r in rows])
    lm = np.array([r["lat_marker_ms"] for r in rows])
    lo = np.array([r["lat_onset_ms"] for r in rows])
    print(f"{tag}: n={len(rows)}  sim fault delivery (marker -> onset) median {np.median(d):.0f} ms, p90 {np.percentile(d, 90):.0f}, "
          f"max {d.max():.0f}")
    print(f"   latency from marker: mean {lm.mean():.1f}, worst {lm.max():.0f} ms | from physical onset: mean {lo.mean():.1f}, "
          f"median {np.median(lo):.0f}, worst {lo.max():.0f} ms")
    for fm in ("stop", "prop", "partial", "intermittent"):
        x = np.array([r["lat_onset_ms"] for r in rows if r["fault"] == fm])
        print(f"     {fm:12s} from onset: mean {x.mean():5.1f} ms, worst {x.max():5.0f} ms")
json.dump(out, open(os.path.join(HERE, "results", "onset_latency.json"), "w"), indent=1)
