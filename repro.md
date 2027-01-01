# Reproduce and files

Everything runs on Ubuntu 24.04 with PX4 v1.17 (SITL), Gazebo Harmonic 8.10 and Python 3.12. ROS 2 is not needed.

**Prerequisites and assumptions:**
- **Gazebo's Python bindings:** apt packages `python3-gz-transport13` and `python3-gz-msgs10`, which come with Gazebo Harmonic. `run_trial.py` adds `/usr/lib/python3/dist-packages` to the venv's path.
- **PX4 location:** PX4 is expected at `~/PX4-Autopilot`. Override it with `PX4_DIR=/path/to/PX4-Autopilot`.
- **What `task2/run_sim.sh` writes:**
  - a symlink `Tools/simulation/gz/models/x500_fdi` in the PX4 tree;
  - `build/px4_sitl_default/etc/logging/logger_topics.txt` (removed on exit).

  It kills leftover `gz sim … default.sdf` processes on exit. Only one simulation can run at a time.
- **Detector settings:** the module defaults are the shipped settings (`task2/README.md`).

```bash
# once
cd ~/TriHard && python3 -m venv .venv && .venv/bin/pip install mujoco numpy scipy matplotlib pyulog pymavlink pandas imageio[ffmpeg] markdown
cd ~/PX4-Autopilot && git apply ~/TriHard/task2/px4_gz_bridge_fault_injection.patch
make px4_sitl EXTERNAL_MODULES_LOCATION=$HOME/TriHard/task2/px4_ext \
     CMAKE_ARGS="-DCMAKE_INSTALL_PREFIX=$HOME/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install"

# Step 0: stock PX4 crash after a motor stop
./setup/run_sitl.sh &  .venv/bin/python setup/crash_test.py --motor 1

# Task 1: every plot and table in 1b/1d (about 12 min; --quick for the main cases only)
cd task1 && ../.venv/bin/python run_benchmark.py | tee results/benchmark_log.txt && cd ..

# Task 2: quick check (3 trials, about 3 min), then the analysis. The analysis needs the full campaign logs, which are not in this repository: run the full benchmark first
.venv/bin/python task2/campaign.py --tag quick --phases hover --faults stop prop partial --motors 1 --healthy-min 0
.venv/bin/python task2/onboard_counts.py campaign random_test random_test_before
.venv/bin/python task2/analyze.py campaign && .venv/bin/python task2/ablation.py && .venv/bin/python task2/onset_latency.py campaign
# full benchmark (about 60 min), the random test flights and the Gazebo videos: see task2/README.md
.venv/bin/python task2/record_video.py --phase forward --fault prop --motor 1 --seed 3005   # Gazebo video, about 1 min

# MuJoCo three-rotor hover video (takeoff, failure, recovery, hover)
cd task1 && MUJOCO_GL=egl ../.venv/bin/python watch.py --takeoff --t-fail 10 --t-end 50 --record results/lqr_takeoff_fail_hover.mp4 && cd ..

# Track B sizing and the sim-vs-real analysis
.venv/bin/python trackB/sizing.py
.venv/bin/python simreal/real_vs_sim.py && .venv/bin/python simreal/robustness.py && .venv/bin/python simreal/rootcause_sensitivity.py
```

| Folder | Contents |
|---|---|
| `setup/` | Setup scripts and the stock-crash plot |
| `task1/` | Model, equilibrium solver, controllers, detector, MuJoCo benchmark, `REPORT.md`, `results/` (plots, KPI tables, videos) |
| `task2/` | PX4 gz-bridge injector patch, PX4 module `fault_detector` (`px4_ext/`), trial and campaign runners, replay, analysis, `results/` |
| `trackB/` | Hardware sizing script, its output and plots |
| `simreal/` | Sim-vs-real scripts, log ids and plots. Put the public logs in `simreal/real_logs/` first |
| `models/` | Skydio X2 MuJoCo model (MuJoCo Menagerie, Apache-2.0) |

**Changes to the PX4 tree:** one patch, `task2/px4_gz_bridge_fault_injection.patch`: the fault injector and the simulated ESC telemetry in the gz bridge's ESC output.

The detector itself is an external module, so it needs no PX4 edits.

**Use of AI tools:** code and text were written with Claude (Anthropic) as an assistant. Every number comes from the scripts in this folder and the logs they make.
