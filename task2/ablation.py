#!/usr/bin/env python3
"""Task 2c tuning, before -> after: each detector change added one at a time, scored on the SAME flights by replay
(fdi_replay.py, which matches the onboard module on these logs).  Flights: the Task 2 campaign (80 faults + 11-min scripted
healthy flight, logs/campaign) and the unseen random-manoeuvre flight (logs/random_test, never used for any choice).

  .venv/bin/python task2/ablation.py          -> results/ablation.{json,md}
"""
import json
import os

import analyze as A

HERE = os.path.dirname(os.path.abspath(__file__))
STEPS = [
    ("A: Task 1 detector (airframe geometry, no actuator model)",
     dict(FD_DELAY=0, FD_TAU_MOT=0.02, FD_TAU_DN=0.0, FD_MATCH=0, FD_AIR_T=0.0, FD_KAPPA=0.0, FD_GEOM=0, FD_DRAG=0.0)),
    ("B: + actuator model (16 ms delay, motor lag 12.5/25 ms, matched filter)",
     dict(FD_DELAY=4, FD_TAU_MOT=0.0125, FD_TAU_DN=0.025, FD_MATCH=1)),
    ("C: + arm 2 s after takeoff", dict(FD_AIR_T=2.0)),
    ("D: + adaptive threshold (kappa 0.4)", dict(FD_KAPPA=0.4)),
    ("E: + vehicle rotor geometry (0.174 m, k_m 0.016)", dict(FD_GEOM=1)),
    ("F: + rotor-drag moment (= shipped)", dict(FD_DRAG=4.68e-6)),
]


def main():
    camp, test = A.load_campaign("campaign"), A.load_campaign("random_test")
    P, out = {}, []
    for name, ov in STEPS:
        P.update(ov)
        S = A.summarize(*A.score(camp, P))
        T = A.summarize(*A.score(test, P))
        row = dict(step=name, settings=dict(P), detected=S["n_detected"], n=S["n_injected"],
                   lat_mean=S["latency_mean_ms"], lat_worst=S["latency_worst_ms"], iso=S["isolation_accuracy"],
                   fa=S["false_alarms"], fa_min=S["false_alarms_per_min"], stalls=S["sim_stalls"],
                   test_fa=T["false_alarms"], test_fa_min=T["false_alarms_per_min"], test_stalls=T["sim_stalls"])
        out.append(row)
        print(row, flush=True)
    json.dump(out, open(os.path.join(HERE, "results", "ablation.json"), "w"), indent=1, default=float)
    L = ["| Step | detected | mean / worst latency [ms] | isolation | false alarms, campaign (per min) | "
         "false alarms, unseen random flight (per min) |", "|---|---|---|---|---|---|"]
    for r in out:
        L.append(f"| {r['step']} | {r['detected']}/{r['n']} | {r['lat_mean']:.0f} / {r['lat_worst']:.0f} | "
                 f"{100 * r['iso']:.0f} % | {r['fa']} ({r['fa_min']:.2f}) | {r['test_fa']} ({r['test_fa_min']:.2f}) |")
    open(os.path.join(HERE, "results", "ablation.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
