# Task 2: fault injection and detection pipeline (PX4 SITL + Gazebo, no ROS)

```
 run_trial.py ──MAVLink offboard (udp 14540)──► PX4 SITL: controllers ─► actuator_motors ─► gz_bridge ──/x500_fdi_0/command/motor_speed──► Gazebo
      │   └──MAV_CMD_USER_1 marker──► vehicle_command (.ulg)            │                    (fault injector +       x500_fdi motor plugins
      │                                    ▲                             │                     simulated ESC RPM)      (prop loss: MotorFailureSystem)
      │                          fault_detector (PX4 module, every gyro sample)   │ esc_status
      │                            in: vehicle_angular_velocity, actuator_motors, esc_status, attitude + velocity (drag term)
      │                            out: motor_fault_status (.ulg, full rate)
      └──gz "/x500_fdi_0/fault" ("stop 2")──────────────────────────────► gz_bridge injector
```

* **Injection (2a).** An injector inside PX4's gz bridge (`px4_gz_bridge_fault_injection.patch`) modifies the rotor speed sent to Gazebo for the faulty motor, after everything PX4's controllers and the detector read, on the simulation clock. PX4's controllers are not told about the fault. A script picks the motor, the fault model and the time (no clicking). Four fault models:

  | Fault | Physical meaning | Simulation |
  |---|---|---|
  | `stop` | Motor or ESC dies | Commanded speed forced to 0; the rotor coasts down with the plugin's 25 ms time constant |
  | `prop` | Propeller lost, motor keeps spinning | Rotor joint forced to 0 at once (PX4 `MotorFailureSystem`), so thrust and drag torque vanish in one step. The ESC reports an unloaded motor at 1.2× the commanded speed |
  | `partial:s` | Weak motor | Speed scaled by √s, so thrust is scaled by s, with s drawn from U(0.3, 0.8) |
  | `intermittent` | Loose connector | Output toggles between 0 and normal: 80–250 ms off, 150–400 ms on |

* **Detection (2b).** Detection runs **onboard**, inside PX4, in the module `px4_ext/src/modules/fault_detector`. It runs on every gyro sample (250 Hz in SITL). The maths is in `FaultDetector.hpp` and in the report. Inputs are the gyro (`vehicle_angular_velocity`), PX4's own motor commands, and ESC speed telemetry for root cause. The output is the uORB topic `motor_fault_status`, logged at full rate.
* **Markers in the `.ulg`.**
  * Injection: `vehicle_command` with command 31010; param1 = 1, param2 = motor, param3 = fault code, param4 = severity.
  * Detection and root cause: `motor_fault_status` fields `state`, `motor`, `fault_type`, `t_detect`, `t_classify`, `latency_ms`. The module also prints a `WARN` log message.
* **Benchmark (2c).**
  * `campaign.py` runs every flight phase × fault model × motor (5 × 4 × 4 = 80 trials, one fresh simulator each). The fault time is random (2.5–7.5 s into the phase), and so is the partial-loss severity. It also runs one 11-minute healthy flight that cycles through all phases.
  * `analyze.py` scores the campaign with `fdi_replay.py`, a line-by-line Python copy of the module. It matches the onboard output on every detection and on nearly every false alarm. `onboard_counts.py` counts what the module actually logged. Both report simulator actuation stalls separately (`fdi_replay.sim_stall`, a ground-truth label).

## Files
| File | Purpose |
|---|---|
| `px4_ext/` | PX4 external module `fault_detector`, plus the custom message `MotorFaultStatus.msg` |
| `px4_gz_bridge_fault_injection.patch` | PX4 gz bridge (ESC output): fault injector (gz topic `/<model>/fault`) and simulated ESC telemetry (`esc_status`) |
| `models/x500_fdi/` | Stock PX4 x500 with motors uprated from 1000 to 1250 rad/s (T/W 2.64; the stock T/W 1.69 cannot hover on three rotors) |
| `run_sim.sh` | PX4 SITL + Gazebo with `x500_fdi` and the logger topic list |
| `logger_topics.txt` | Topics logged in Task 2 trials (full-rate gyro, motors, ESC, `motor_fault_status`, ground truth) |
| `run_trial.py` | One trial: fresh sim, MAVLink offboard phase, scripted fault, `.ulg` kept |
| `campaign.py` | The benchmark matrix (`--before` flies the detector model before tuning) |
| `fdi_replay.py` | Offline replay of the module on a `.ulg` (same equations), and the simulator-stall label |
| `analyze.py` | Metrics, confusion matrix, latency vs phase, threshold sweep |
| `ablation.py` | Before → after: each tuning step added one at a time, on the same flights |
| `onboard_counts.py` | Detections and false alarms as logged onboard |
| `onset_latency.py` | Latency from the physical fault onset in ground truth |
| `identify.py` | Least-squares check of the torque model on healthy flight (k_m) |
| `plot_trial.py` | Per-trial plot with injection, detection and root-cause markers |
| `record_video.py` | Gazebo recording of one trial: a camera spawned into the world follows the drone; labels from the `.ulg` |
| `video/` | The two recorded trials (`.mp4`, `.json`) and `stills.png` |
| `logs/` | Not in this repository (about 820 MB). The commands below make it |
| `results/` | `campaign/` (metrics, plots), `sweep/` (threshold Pareto), `ablation.{md,json}`, `onset_latency.*` |

## Setup (once)
```bash
cd ~/PX4-Autopilot
git apply ~/TriHard/task2/px4_gz_bridge_fault_injection.patch
make px4_sitl EXTERNAL_MODULES_LOCATION=$HOME/TriHard/task2/px4_ext \
     CMAKE_ARGS="-DCMAKE_INSTALL_PREFIX=$HOME/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install"
```
Warning: if CMake configuration fails, PX4's Makefile deletes `build/px4_sitl_default`.

## Run
```bash
cd ~/TriHard
# fly
.venv/bin/python task2/run_trial.py --phase forward --fault prop --motor 1 --gui      # watch one trial
.venv/bin/python task2/campaign.py --tag quick --phases hover --faults stop prop partial --motors 1 --healthy-min 0   # 3-trial check, ~3 min
.venv/bin/python task2/campaign.py --tag campaign --seed0 3000                         # full benchmark, ~60 min
.venv/bin/python task2/run_trial.py --phase healthy --random-healthy --seed 777 --minutes 8 --name healthy_random_777 --logdir task2/logs/random_test
.venv/bin/python task2/run_trial.py --phase healthy --random-healthy --seed 777 --minutes 8 --name healthy_random_777 --logdir task2/logs/random_test_before --param FD_GEOM=0 --param FD_DRAG=0
# analyse (no simulator needed; uses the logs made above)
.venv/bin/python task2/onboard_counts.py campaign random_test random_test_before        # what the module logged onboard
.venv/bin/python task2/analyze.py campaign                                             # replay metrics + plots -> results/campaign
.venv/bin/python task2/analyze.py campaign --sweep --label sweep                       # threshold sweep -> results/sweep
.venv/bin/python task2/ablation.py                                                     # before -> after table
.venv/bin/python task2/onset_latency.py campaign                                       # latency from the physical onset
.venv/bin/python task2/identify.py task2/logs/campaign/healthy.ulg                     # k_m check
.venv/bin/python task2/plot_trial.py task2/logs/campaign/hover_stop_m1.ulg             # per-trial plot
# videos (simulator needed, about 1 min each)
.venv/bin/python task2/record_video.py --phase forward --fault prop --motor 1 --seed 3005
.venv/bin/python task2/record_video.py --phase hover --fault stop --motor 2 --seed 3001
```

Module defaults are the shipped settings: `FD_THR 0.3, FD_PERSIST 3, FD_DELAY 4, FD_TAU_MOT 0.0125, FD_TAU_DN 0.025, FD_MATCH 1, FD_AIR_T 2, FD_KAPPA 0.4, FD_RC_RULE 1, FD_SYNC 1, FD_GEOM 1 (FD_LX 0.174, FD_LY 0.174, FD_KM 0.016), FD_DRAG 4.68e-6`. `run_trial.py` also sets them explicitly, because PX4 logs only parameters that were set or used.
