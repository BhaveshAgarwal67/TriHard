#!/usr/bin/env python3
"""Task 2c benchmark campaign: every flight phase x fault model x motor, one fresh simulator per trial, random fault
time (and random partial severity) from a per-trial seed, plus one long healthy flight for the false-alarm rate.
Resumable: trials whose .json already exists are skipped.

  .venv/bin/python task2/campaign.py --tag campaign --seed0 3000           # shipped detector (module defaults)
  .venv/bin/python task2/campaign.py --tag campaign_before --seed0 3000 --before    # same flights, 'before' model settings
  .venv/bin/python task2/campaign.py --tag quick --phases hover forward --faults stop --healthy-min 0
"""
import argparse
import itertools
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PHASES = ("hover", "forward", "climb", "descent", "yaw")
FAULTS = ("stop", "prop", "partial", "intermittent")
# the detector model before the last tuning step (PX4 airframe geometry, no rotor drag; ablation.py steps D vs F)
BEFORE = ["FD_GEOM=0", "FD_DRAG=0"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--phases", nargs="+", default=list(PHASES))
    ap.add_argument("--faults", nargs="+", default=list(FAULTS))
    ap.add_argument("--motors", nargs="+", type=int, default=[1, 2, 3, 4])
    ap.add_argument("--healthy-min", type=float, default=11.0)
    ap.add_argument("--param", action="append", default=[])
    ap.add_argument("--seed0", type=int, default=1000)
    ap.add_argument("--before", action="store_true",
                    help="'before' detector model: PX4 airframe rotor geometry, no rotor-drag term (see REPORT 2c)")
    a = ap.parse_args()
    if a.before:
        a.param = BEFORE + a.param
    logdir = os.path.join(HERE, "logs", a.tag)
    os.makedirs(logdir, exist_ok=True)
    py = os.path.join(HERE, "..", ".venv", "bin", "python")
    jobs = []
    for k, (ph, fa, mo) in enumerate(itertools.product(a.phases, a.faults, a.motors)):
        jobs.append(dict(name=f"{ph}_{fa}_m{mo}", args=["--phase", ph, "--fault", fa, "--motor", str(mo),
                                                         "--seed", str(a.seed0 + k)]))
    if a.healthy_min > 0:
        jobs.append(dict(name="healthy", args=["--phase", "healthy", "--minutes", str(a.healthy_min), "--seed", "1"]))
    t0 = time.time()
    for i, j in enumerate(jobs):
        if os.path.exists(os.path.join(logdir, j["name"] + ".json")):
            continue
        cmd = [py, os.path.join(HERE, "run_trial.py"), *j["args"], "--name", j["name"], "--logdir", logdir]
        for p in a.param:
            cmd += ["--param", p]
        for attempt in range(2):                   # one retry if the simulator did not come up
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode == 0:
                break
            time.sleep(5)
        tail = [l for l in r.stdout.splitlines() if "INJECTED" in l or "ERROR" in l or "[trial]" in l]
        print(f"[{i + 1}/{len(jobs)} {time.time() - t0:6.0f}s] {j['name']}: " + " | ".join(tail), flush=True)


if __name__ == "__main__":
    main()
