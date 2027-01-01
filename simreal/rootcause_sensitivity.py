#!/usr/bin/env python3
"""Root-cause sensitivity to the simulated ESC telemetry (the gz-bridge ESC model reports 1.2 x command for a lost prop, an
assumption).  Rescale the failed motor's ESC speed after a prop-loss injection to k x command and compare the old
rule (eta > 1.05 -> prop) with the new rule (IMU loss > 0.8 and eta >= 0.7 -> prop).  Task 2 campaign, replay.
  .venv/bin/python simreal/rootcause_sensitivity.py
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "task2"))
import analyze as A  # noqa: E402

out = []
for tag in ("campaign",):
    runs = A.load_campaign(tag)
    for k in (0.6, 0.8, 1.0, 1.2):
        for rule in (0, 1):
            saved = []
            for meta, fl in runs:
                if meta["fault"] == "prop" and fl.t_inj is not None:
                    i = meta["motor"] - 1
                    saved.append((fl, fl.w_esc.copy()))
                    after = fl.t >= fl.t_inj
                    fl.w_esc[after, i] *= k / 1.2
            rows, fa, hs = A.score(runs, dict(FD_RC_RULE=rule))
            for fl, w in saved:
                fl.w_esc = w
            S = A.summarize(rows, fa, hs)
            res = dict(campaign=tag, eta_prop=k, rule="new" if rule else "old",
                       root_cause=S["root_cause_accuracy_rpm"],
                       by_fault={f: v["root_cause_rpm"] for f, v in S["by_fault"].items()})
            out.append(res)
            print(res, flush=True)
json.dump(out, open(os.path.join(HERE, "rootcause_sensitivity.json"), "w"), indent=1)
