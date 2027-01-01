# Task 2: Fault injection and detection pipeline

**Summary.** The pipeline runs in PX4 SITL with Gazebo Harmonic and no ROS:
- **Injection:** a script injects four fault models (stop, prop loss, partial, intermittent), on any motor, at a random time, in five flight phases. The injector sits inside PX4's gz bridge, on the plant side: PX4's controllers are not told.
- **Detection:** runs **onboard in PX4**, as a new module (`fault_detector`) on every gyro sample. It reports *that* a rotor failed, *which* one, and *why*.
- **Logging:** injection and detection are both marked in the `.ulg`.

How to run it is in `task2/README.md`.

> **What is real PX4 and what is simulated in these results:**
> - **Real PX4 code:** the flight stack, the estimator, the controllers, the logger, and my detector module running inside it.
> - **Simulated:** the vehicle physics and sensors (Gazebo Harmonic, uprated x500), the faults (my injector in PX4's gz bridge), and **the ESC speed telemetry, which that injector generates**: stop = coasting rotor speed, weak motor = √s × command, prop loss = 1.2 × command (an assumption, tested in 2b).
>
> Detection and isolation use only the simulated IMU. Root cause also uses the simulated telemetry.

**Results in short** (all counted from the module's own output in the `.ulg`):
- **80 injected faults** (5 flight phases × 4 fault models × 4 motors, each on a fresh simulator): **80/80 detected, 80/80 correct motor, 80/80 correct root cause** (79/80 IMU-only).
- **Latency:** a total loss (stop, prop) is detected a mean **3–4 ms, worst 12 ms, after the fault shows in ground truth**. From the injection marker it is 42–45 ms mean, most of which is Gazebo delivering the fault.
- **False alarms: 0.14 per minute** over 29 healthy minutes, and **0.12 per minute on an unseen random-manoeuvre flight** that no choice was made on.
- **Tuning (before → after):** the main gain came from giving the detector the *vehicle's* rotor geometry instead of PX4's airframe numbers, plus a rotor-drag moment. On the unseen flight, flown onboard both ways: **23 false alarms (2.82 /min) before, 1 (0.12 /min) after.**

## What was reused, and what is new

| Reused | From | What I changed |
|---|---|---|
| Torque-residual detector | My Task 1 (`task1/detector.py`), after [F10] | Ported to C++ as a PX4 module. Added actuator delay and motor lag, matched filtering, the vehicle's geometry, a rotor-drag term, an adaptive threshold, takeoff gating, root cause and re-arm |
| `MotorFailureSystem` gz plugin | PX4 (`src/modules/simulation/gz_plugins/motor_failure`, BSD-3) | Used unchanged, for the prop-loss model only |
| Module skeleton | PX4 `src/examples/work_item` (BSD-3) | Structure only |
| x500 Gazebo model | PX4 `x500` | Motors uprated from 1000 to 1250 rad/s (T/W 2.64; the stock T/W 1.69 cannot hover on three rotors, Track B) |

**Changes to the PX4 tree:**
- One patch, `px4_gz_bridge_fault_injection.patch` (about 200 lines, in the gz bridge's ESC output): the fault injector and the simulated ESC telemetry (`esc_status`), on PX4's own output path and simulation clock.
- The module itself is an external module (`EXTERNAL_MODULES_LOCATION`), so it needs no source edits inside PX4. At run time the launcher adds a model symlink and a logger topic list (see Reproduce).

---

## 2a. Fault injection

**Where the fault enters.** PX4's control allocator publishes `actuator_motors`; PX4's gz bridge turns them into rotor speed commands ω_cmd (rad/s) and sends them to the Gazebo motor plugins. The injector sits in the bridge, *after* everything PX4's controllers and the detector read: it modifies the speed actually sent to Gazebo for the faulty motor. So the fault is in the *plant*: PX4 keeps commanding the motor as if it were healthy, exactly like a real ESC failure. A script triggers it with a gz message on `/x500_fdi_0/fault` (`"stop 2"`, `"partial 3 0.55"`, `"prop 1"`, `"intermittent 4"`, `"none"`); the bridge applies it to the next motor command.

**Thrust model.** The Gazebo motor model gives thrust f = k ω². So scaling thrust by s means scaling speed by √s.

| Model | What it means | How it is simulated |
|---|---|---|
| Complete stop | Motor or ESC dies | Plant command ω = 0. The plugin's first-order rotor filter (τ_down = 25 ms) spins the rotor down, so thrust decays over about 25 ms, like a rotor coasting to rest |
| Propeller loss | Motor spins, no thrust | Rotor joint forced to 0 in the same physics step (`MotorFailureSystem`), so thrust *and* drag torque vanish as a step. Simulated ESC speed = 1.2 ω_cmd (unloaded motor; assumed value) |
| Partial loss | Weak or damaged motor | ω_plant = √s · ω_cmd, so thrust is scaled by s ~ U(0.3, 0.8); ESC speed = ω_plant |
| Intermittent | Loose connector | Plant output toggles between 0 and normal: off 80–250 ms, on 150–400 ms |

**Simulated ESC telemetry.** This is what bidirectional DShot gives on real hardware. The bridge passes the speed above through the same first-order rotor filter as the plugin (τ_up 12.5 ms, τ_down 25 ms), adds 1 % noise, and publishes PX4's `esc_status`. The module reads it through the normal uORB topic, as it would on a real vehicle.

**Scripted, timed, any motor.** `run_trial.py --phase P --fault F --motor M [--severity s]`:
1. boots a fresh simulator;
2. flies the phase in offboard mode over MAVLink;
3. draws the fault time t_f ~ U(2.5, 7.5) s into a 10 s phase segment, from the trial seed;
4. at t_f, sends the gz fault message and, in the same instant, a MAVLink `COMMAND_LONG` 31010 (`MAV_CMD_USER_1`).

PX4 publishes that command to `vehicle_command`, which is logged. **The injection marker in the `.ulg`** has param1 = 1, param2 = motor, param3 = fault code, param4 = severity. It also tells the module the injection time, so the module can log its own latency.

*Timing bias.* The marker and the fault travel separate paths: MAVLink to PX4, and gz-transport to the bridge and on to the Gazebo physics. The ground truth shows the fault reaches the physics a median **30 ms** after the marker (p90 114 ms, including the rotor spinning down for stop and partial faults). So marker-based latencies are an upper bound; the latency that matters is measured from the physical onset (2c).

---

## 2b. Detection, isolation and root cause (onboard PX4 module)

`task2/px4_ext/src/modules/fault_detector/FaultDetector.cpp` is a work item triggered by every `vehicle_angular_velocity` sample (250 Hz here). It uses the IMU, plus ESC speed for root cause only.

### Residual
In body FRD, with ω the gyro and ω̇ PX4's filtered gyro derivative (`xyz_derivative`, first-order low-pass at `IMU_DGYRO_CUTOFF` = 30 Hz):

```
f_cmd,i = k (ω_min + u_i (ω_max − ω_min))²          thrust PX4 commands (u = actuator_motors)
ω̂_i     ← ω̂_i + Δt/(τ+Δt) (√(f_cmd,i(k − D)/k) − ω̂_i),   f̂_i = k ω̂_i²     delay D, then motor lag τ
τ_drag  = c_D (Σ ω̂_i) (−v_y, v_x, 0)ᵀ                v = body-frame velocity (FRD)
τ_model = B f̂ − ω × Jω − γ ω_z e₃ + τ_drag,   B = [b_1 … b_4],  b_i = (−y_i, x_i, k_m,i)
r       = J ω̇ − LPF_match(τ_model)                                              [N m]
```

**Actuator model.** τ = 12.5 ms spinning up and 25 ms spinning down (`FD_TAU_MOT`, `FD_TAU_DN`; exactly the Gazebo plugin's `timeConstantUp/Down`). The delay D = 4 samples (16 ms, `FD_DELAY`) is the transport delay from command to rotor plus filter lag; it is the one actuator constant fitted from flight data (minimising the healthy residual).

**Rotor geometry b_i.** The torque of a unit thrust along −z at rotor position (x_i, y_i) is p × (0, 0, −1) + k_m (0, 0, 1). The module uses the vehicle's symmetric geometry, arms `FD_LX` = `FD_LY` = 0.174 m and `FD_KM` = 0.016 m (`FD_GEOM = 1`). `FD_GEOM = 0` instead copies PX4's control-allocation parameters `CA_ROTORi_PX/PY/KM`. Those are *not* the vehicle's numbers: rotors at (±0.13, ±0.20–0.22) m and k_m = 0.05. The allocator only needs the right signs and ratios, but a residual needs the true torques, and that difference is the main tuning result in 2c.

**Rotor-drag moment τ_drag.** Gazebo's motor plugin (like a real rotor) produces an in-plane drag force −c_d |ω_i| v⊥ on each rotor. The rotors sit h ≈ 0.058 m above the centre of mass, so these forces add up to a rolling/pitching moment h·c_d·Σω_i·(−v_y, v_x) that grows with airspeed. With the SDF's c_d = 8.06·10⁻⁵, `FD_DRAG` = h·c_d = 4.68·10⁻⁶ N m/((rad/s)(m/s)): about 0.09 N·m at 8 m/s. A least-squares fit of the healthy residual on this regressor (`identify.py`) gives **4.58·10⁻⁶ on the scripted healthy flight and 4.52·10⁻⁶ on the unseen random flight**, within 3 % of the physical value; it explains 88 % of the roll/pitch residual variance.

**What is identified and what is copied (disclosure):**
- **Copied from the Gazebo model (oracle values):** thrust coefficient `FD_KF`, speed range `FD_WMIN/WMAX`, inertia `FD_IXX…IZZ`, rotor geometry, motor time constants and c_d. On a real vehicle these come from a thrust stand, CAD or a swing test, and an identification flight (Track B test plan).
- **Checked against flight data:** k_m (least squares on healthy yaw dynamics, `identify.py`: 0.0159, R² = 0.99) and the drag coefficient (above). The roll/pitch arms cannot be identified this way on closed-loop data (R² 0.45–0.54: feedback correlates the command with the gyro noise), so they are checked through the false-alarm behaviour instead (2c).
- **Fitted from flight data:** the transport delay D = 16 ms.

**`LPF_match`** (`FD_MATCH`) is the same first-order low-pass PX4 applies to ω̇. Without it, a fast healthy manoeuvre leaves a filter-lag transient in r, because ω̇ is delayed by the filter but τ_model is not.

### Fault signature
If rotor i keeps only (1 − d) of its thrust, the true torque is B f̂ − d f̂_i b_i, so

```
r = −d f̂_i b_i      (plus noise and model error)
```

- **The direction of r says which rotor.** The four b_i of a quad X differ in sign pattern.
- **The magnitude says how much.** d is the lost thrust fraction.

In hover, a total loss gives ‖r_xy‖ = f̂ ‖(x_i, y_i)‖ = 5.1 N × 0.246 m ≈ 1.25 N·m. The healthy noise floor in hover is about 0.008 N·m.

### Decision and isolation
- **Detect** when ‖r_xy‖ > η for `FD_PERSIST` = 3 consecutive samples (12 ms), with the adaptive threshold η = `FD_THR` + `FD_KAPPA` ‖[B(f_cmd(k−D) − f̂)]_xy‖, `FD_THR` = 0.3 N·m (≈ 25 % of a total-loss signature), κ = 0.4. The second term is the torque still "in flight" through the actuator model, which is where any timing error lives. At the onset of a real fault PX4 hasn't reacted yet, so f_cmd ≈ f̂ and the threshold is still FD_THR. This is the classic adaptive-threshold idea from model-based FDI. The test runs only while airborne (`vehicle_land_detected`) and from `FD_AIR_T` = 2 s after takeoff (ground contact during spool-up is not in the free-body model).
- **Isolate** on the window mean r̄ with one-parameter least squares per rotor, constrained to 0 ≤ d̂ ≤ 1.5:

  ```
  d̂_i = −b_iᵀ r̄ / (f̂_i ‖b_i‖²),    î = argmin_i ‖r̄ + d̂_i f̂_i b_i‖
  ```

  The constraint d̂ ≥ 0 matters: on a quad X, the diagonal rotors i and j have b_i ≈ −b_j in xy. Without the constraint, a loss on i also fits as a negative loss (a thrust *gain*) on j. Only the sign of the small yaw component (k_m/l ≈ 0.09) would separate them, so the constraint does the work.

### Root cause (why it failed)
Over `FD_CLS_T` = 0.5 s after the detection, the module averages two quantities for the isolated rotor:
- the loss estimate d̄;
- the ESC speed ratio η = ω_ESC / ω̂_cmd. Here ω̂_cmd = √(f̂/k) is the *lagged* commanded speed, so a healthy rotor reads η ≈ 1.

| Fault | Thrust (seen by IMU) | ESC speed | Signature |
|---|---|---|---|
| stop | 0 → d̄ ≈ 1 | → 0 | η < 0.35 |
| prop loss | 0 → d̄ ≈ 1 | keeps turning (unloaded) | d̄ > 0.8 and η ≥ 0.7 |
| partial s | s → d̄ ≈ 1 − s | √s (weak motor) | otherwise |
| intermittent | toggles | toggles | fault disappears and returns inside the window |

**Rules, in order** (`FD_RC_RULE = 1`):
1. **Intermittent** if the fault "disappears" at least once: η goes below 0.35, then above 0.7, or the residual stays below FD_THR/2 for 20 ms.
2. **With ESC data:** η < 0.35 → stop; d̄ > 0.8 and η ≥ 0.7 → prop loss (the IMU says the thrust is gone, the ESC says the motor still turns); otherwise → partial.
3. **IMU only** (`FD_RPM_EN = 0`): d̄ > 0.8 → "total loss" (stop or prop can't be told apart, because in both the thrust and the drag torque vanish); otherwise → partial.

The d̄ > 0.8 split is clean in the campaign: d̄ = 0.96–1.00 for every stop and prop loss, 0.35–0.66 for every partial loss.

**Root cause vs the telemetry assumption.** The simulated ESC reports a lost prop as 1.2 × command; that number is an assumption. A simpler rule (*rule 0*: η > 1.05 → prop loss) would depend on it entirely. I replayed the campaign with the prop-loss telemetry rescaled to k × command (`simreal/rootcause_sensitivity.py`):

| Unloaded-motor speed ratio k | Root cause, rule 0 (prop correct) | Root cause, shipped rule 1 (prop correct) |
|---|---|---|
| 0.6 | 75 % (0 %) | 75 % (0 %) |
| 0.8 | 75 % (0 %) | **100 % (100 %)** |
| 1.0 | 75 % (0 %) | **100 % (100 %)** |
| 1.2 (simulated) | 100 % (100 %) | 100 % (100 %) |

The shipped rule only assumes a motor that lost its prop keeps turning at ≥ 70 % of command.

**Why ESC RPM is used:**
- Stop and prop loss are *identical to the IMU* once the thrust is gone; only the rotor speed separates them.
- Bidirectional DShot telemetry costs nothing extra on modern ESCs, and Track B already recommends RPM-telemetry ESCs.
- The IMU alone still does detection and isolation; ESC data is used only for the *why*.

### Output and logging
The uORB topic `motor_fault_status` (custom message `MotorFaultStatus.msg`) is published every gyro sample and logged at full rate. It carries the residual and the statistic; the state (0 monitoring / 1 detected / 2 classified), motor, d̂, η and fault type; `t_detect`, `t_classify`, the injection marker and `latency_ms`; an alarm counter; and the compute time per update. The module also prints `WARN rotor fault: motor M …` and `root cause …`. After `FD_REARM_T` = 2 s of quiet residual it re-arms, so every false alarm in a long healthy flight is counted.

**Deterministic command alignment (`FD_SYNC = 1`).** The detector and PX4's control allocator run on different work queues, so after a gyro sample the newest motor command may or may not already include that sample. The module uses only a command whose timestamp is no later than the gyro sample. That makes it deterministic and lets the offline replay (`fdi_replay.py`) reproduce it.

### Compute cost
One update is a 3 × 4 matrix–vector product, two 3 × 3 products, a cross product, the lag and delay buffers, and, at detection only, four 3-vector least-squares fits: about 100 floating-point operations. Measured from `compute_us` in the campaign logs (every fourth log, 272,000 updates): **median 1.2 µs, p99 16 µs** per update on the desktop, including uORB overhead; the tail is OS scheduling. **Not measured on hardware.** 1.2 µs is about 5,000 cycles on a ~4 GHz desktop core; by cycle scaling that is roughly 10 µs on a 480 MHz STM32H7, about 1 % CPU at a 1 kHz gyro rate. It should be measured with PX4's `perf` counters on the board.

---

## 2c. Benchmark

### Campaign design
| | |
|---|---|
| Flight phases | hover (10 m); forward flight at **8 m/s**; climb at 2 m/s; descent at 1.5 m/s; yaw rotation at 1.5 rad/s. All are PX4 offboard setpoints |
| Fault models | stop, prop loss, partial (s ~ U(0.3, 0.8)), intermittent |
| Motors | 1–4 |
| Fault time | uniform 2.5–7.5 s into a 10 s phase segment, from a per-trial seed |
| Trials | 5 × 4 × 4 = **80 faulted flights** (seeds 3000–3079), each on a fresh simulator, **plus an 11-minute scripted healthy flight** that cycles all phases (hard starts and stops at ±8 m/s, yaw, climb, descent). `logs/campaign/` |
| Unseen test flight | an **8-minute healthy flight with seeded random manoeuvres** (seed 777: legs at 4–10 m/s in random headings, yaw at ±0.5–2 rad/s, climbs and descents, random durations). Flown once with the shipped detector (`logs/random_test/`) and once with the "before" model (`logs/random_test_before/`). No setting was chosen on it |
| Healthy exposure | the healthy flight plus the pre-fault part of every trial: 29.1 minutes, plus 8.2 minutes in the test flight |

### Metrics, and why these ones
| Metric | Definition | Why |
|---|---|---|
| Detection rate | faults detected within 3 s / faults injected | Must be about 1. A missed total loss is a crash |
| Detection latency | t_detect − t_inject, from the gyro sample of the detection vs the `.ulg` marker; mean and worst. Also from the physical onset in ground truth, because the simulator delivers faults late | Task 1 H2: the relaxed-hover LQR loses little altitude up to about 50 ms of total delay and crashes at 150 ms, so latency is the budget that matters |
| Isolation accuracy | correct motor / detected | The fault-tolerant controller needs the right rotor. A wrong rotor is worse than none |
| Root-cause accuracy | correct type / detected, with ESC and IMU-only | Changes the response: land vs keep flying |
| False alarms per minute | detections while healthy and airborne, per minute of armed, healthy, airborne flight | A false switch to a 3-rotor controller makes a healthy drone spin |

### Results, counted onboard
Everything in this table is the module's own `motor_fault_status` in each `.ulg` (`onboard_counts.py`).

| Metric | 80-trial campaign + 11-min scripted healthy flight | **Unseen** random-manoeuvre flight (8.2 min) |
|---|---|---|
| Detected | **80/80** | (no fault) |
| Correct motor | **80/80** | |
| Root cause with ESC | **80/80** | |
| Root cause, IMU only (replay) | 79/80 | |
| Latency from the **physical onset** (ground truth; a lower bound), mean / worst | stop 3 / 12 ms, prop 4 / 12 ms, partial 22 / 76 ms, intermittent 23 / 412 ms | |
| Latency from the injection marker, mean / median / worst | 56 / 32 / 576 ms | |
| **False alarms** | **4 in 29.1 healthy min = 0.14 /min** (2 are simulator stalls → 0.07 /min) | **1 in 8.2 min = 0.12 /min** |

Per phase and fault model (replay, `analyze.py`; replay and onboard agree on all 80 detections, same motor):

| Phase | n | detected | mean latency [ms] | worst [ms] | false alarms (pre-fault) |
|---|---|---|---|---|---|
| hover | 16 | 100 % | 50 | 188 | 0 |
| forward | 16 | 100 % | 90 | 576 | 3 |
| climb | 16 | 100 % | 45 | 140 | 0 |
| descent | 16 | 100 % | 47 | 140 | 0 |
| yaw | 16 | 100 % | 45 | 176 | 0 |

| Fault model | n | detected | mean latency [ms] | worst [ms] | isolation | root cause (ESC) | root cause (IMU only) |
|---|---|---|---|---|---|---|---|
| stop | 20 | 100 % | 42 | 176 | 100 % | 100 % | 100 % |
| prop | 20 | 100 % | 45 | 144 | 100 % | 100 % | 100 % |
| partial | 20 | 100 % | 71 | 224 | 100 % | 100 % | 100 % |
| intermittent | 20 | 100 % | 64 | 576 | 100 % | 100 % | 95 % |

![latency vs phase](results/campaign/latency_vs_phase.png)
![confusion](results/campaign/confusion.png)

### Reading the latencies
`task2/onset_latency.py` finds the **physical onset** in each trial: the first ground-truth sample where the roll/pitch rate leaves its 40 ms trend by more than 0.05 rad/s, and measures the onboard detection from there.

| | Marker → onset (simulator delivery), median / p90 / max | Latency from marker, mean / worst | **Latency from onset, mean / worst** |
|---|---|---|---|
| All 80 | 30 / 114 / 180 ms | 56 / 576 ms | **13 / 412 ms** |
| stop / prop | | | **3 / 12 ms, 4 / 12 ms** |
| partial / intermittent | | | **22 / 76 ms, 23 / 412 ms** |

- **Total losses are caught almost as soon as they physically happen.** The onset-based number is a lower bound: 10 of 80 onset latencies are *negative* (the detector fired before my ground-truth rule), so the rule fires a little late. The detector cannot really be faster than its 3-sample persistence (12 ms) plus the derivative filter. The true latency lies between the two columns.
- **The marker-based numbers are an upper bound.** They include Gazebo delivering the fault (median 30 ms, with a tail to 180 ms for prop loss and partial faults whose cause I did not find; it lies after the point where the marker is written).
- **Partial and intermittent faults take longer** because the signature d·f̂·|b| is smaller and the adaptive threshold rises once PX4 reacts. A partial loss usually doesn't need a three-rotor controller, so this is the right trade-off.
- **The 576 ms worst case** is an intermittent fault whose first 120 ms "off" pulse never reached the Gazebo physics (the simulated ESC speed fell, the ground-truth body did not move); the detector fired on the next pulse.

### Tuning: before → after
**What was tuned: the detector's torque model.** Each change is added one at a time and scored on *the same flights* by replay (`ablation.py`; the replay reproduces the onboard module, see the check below). Step A is the Task 1 detector as first ported; F is what ships.

| Step | detected | mean / worst latency [ms] | isolation | false alarms, campaign (per min) | false alarms, unseen random flight (per min) |
|---|---|---|---|---|---|
| A: Task 1 detector (airframe geometry, no actuator model) | 79/80 | 44 / 176 | 100 % | 63 (1.98) | 50 (6.10) |
| B: + actuator model (16 ms delay, motor lag 12.5/25 ms, matched filter) | 80/80 | 49 / 196 | 100 % | 50 (1.57) | 45 (5.49) |
| C: + arm 2 s after takeoff | 80/80 | 49 / 196 | 100 % | 49 (1.68) | 45 (5.51) |
| D: + adaptive threshold (kappa 0.4) | 80/80 | 50 / 212 | 100 % | 49 (1.68) | 23 (2.82) |
| E: + vehicle rotor geometry (0.174 m, k_m 0.016) | 79/80 | 48 / 188 | 100 % | 5 (0.17) | 2 (0.25) |
| F: + rotor-drag moment (= shipped) | 80/80 | 55 / 576 | 100 % | 5 (0.17) | 1 (0.12) |

What each step did:
- **B, the actuator model, matters for timing** (63 → 50 alarms in the campaign). At velocity steps PX4 saturates the motors within one 4 ms sample; any timing error ε in the model torque gives an error of about ε · dτ/dt, which is huge at saturation. Delay and lag remove the worst of it.
- **D, the adaptive threshold,** halves the alarms on the random flight (45 → 23); on the scripted flights it changes nothing.
- **E, the vehicle's rotor geometry, is the big one** (49 → 5 alarms in the campaign, 23 → 2 on the unseen flight). With PX4's airframe numbers the roll arm is 0.21 m instead of 0.174 m, so the model torque overshoots J ω̇ by about 25–30 % on every fast roll step, and k_m is 3× too large in yaw. Isolation was 100 % either way (the b_i still point the right way), but the false alarms came from exactly that overshoot.
- **F, the rotor-drag moment,** removes a steady roll/pitch residual in fast flight that changes sign with direction: the median ‖r_xy‖ above 6 m/s drops from 0.11–0.12 to 0.02 N·m (`identify.py`), so fast legs no longer sit at a third of the threshold. On the alarm counts it takes the unseen flight from 2 to 1 and recovers the one detection step E missed. It also delays one trial (forward flight, intermittent, motor 4) from 172 to 576 ms: without the drag bias adding to the residual it waits for the second "off" pulse, because the first one never reached the Gazebo physics (*Reading the latencies*). That single trial is the worst case in every table.

**Onboard check of the before/after** (both flown on the same seeded random flight, counted from the module's own output):

| Unseen random flight, seed 777 | Airborne min | Onboard false alarms | Replay false alarms |
|---|---|---|---|
| **Before** (`--before`: PX4 airframe geometry, no drag term; = step D) | 8.2 | **23 (2.82 /min; 1 simulator stall)** | 25 |
| **After** (shipped; = step F) | 8.2 | **1 (0.12 /min)** | 1 |

So the tuning holds onboard: **23 → 1 false alarms** on a flight no setting was chosen on, while the campaign shows every fault is still detected. The same comparison also checks the replay used for the ablation: it counts 25 vs 23 alarms onboard before and 1 vs 1 after; on the campaign it reproduces all 80 detections with the same motor, and 5 vs 4 false alarms.

**Threshold sweep** (shipped model, campaign flights, replay; labels are FD_THR in N·m). At FD_THR = 0.2 N·m the detector keeps 80/80 at the same false-alarm rate with a mean latency of 45 ms instead of 56 ms. It is a candidate default, validated only in replay; the shipped 0.3 is what was flown. Lower thresholds bring false alarms back and start missing faults (0.1 N·m: 97 % detected, 9 alarms), because a latched false alarm blocks the real detection; higher ones slow detection (0.8 N·m: 103 ms mean, 99 % detected).

![pareto](results/sweep/pareto_threshold.png)

### Simulator actuation stalls (labelled, never hidden)
Some of the remaining alarms are simulator artifacts: at a few hard command steps PX4 sends full differential thrust and the Gazebo body does not respond for ~100 ms (ground-truth rates flat), which is physically impossible. The test harness labels them from **ground truth** (`fdi_replay.sim_stall`, never used by the detector): over the 80 ms before an alarm, the modelled torque predicts a rate change Δω_pred > 0.3 rad/s but the true body changes by less than 25 % of it. Real faults do the opposite (the body rotates *more* than predicted). The separation is clean: in stalls the true change is 0.00–0.03 rad/s, in every other alarm ≥ 0.2 rad/s. All tables count stalls as false alarms; the "excl. stalls" figures are extra. On real hardware ESC telemetry (which really measures the rotor) would expose the same situation. Heavy CPU load on the host makes stalls more frequent, so the campaign was flown with nothing else running.

### Videos (Gazebo recordings)
Two trials recorded in Gazebo (`record_video.py`). They are ordinary trials with the shipped detector; the recording only adds a camera to the Gazebo world, which follows the drone, and nothing in PX4 changes. The labels come from each trial's own `.ulg`: the injection marker and the module's `motor_fault_status`. After the detection, stock PX4 keeps flying and loses control, because there is no three-rotor controller in PX4 (Limitations). These two flights are extra, not part of the campaign statistics.

[Video](video/forward_prop_m1.mp4): Forward flight at 8 m/s, motor 1 propeller lost: detected onboard 24 ms after the injection marker, root cause "propeller loss".

[Video](video/hover_stop_m2.mp4): Hover at 10 m, motor 2 stopped: detected onboard 32 ms after the injection marker, root cause "stop".

![Gazebo stills](video/stills.png)

*Stills from the two recordings (top: forward flight, propeller loss; bottom: hover, motor stop): 1 s before the fault, 0.5 s after, 1.6 s after, and the end of the clip.*

### Logs
The raw `.ulg` logs (about 820 MB) are not in this repository. `campaign.py` makes them again in `task2/logs/`, each with a `.json` holding the trial settings, seed and event log. In every `.ulg`:
- the injection is `vehicle_command` 31010 (param1 = 1);
- detection and root cause are `motor_fault_status`, plus the `WARN` log messages.

### Limitations (honest)
- **No fault-tolerant controller in PX4.** After the detection, stock PX4 keeps flying and crashes. The three-rotor controller exists only in MuJoCo (Task 1d).
- **ESC telemetry failure modes are not modelled.** A real dead ESC usually *stops reporting*, rather than reporting a coasting speed, and the module only checks that `esc_status` as a whole is fresh, not each channel. A per-channel freshness check, with "telemetry lost" treated as evidence for a stop, is the fix. I did not implement it.
- **The ESC telemetry is simulated by my injector, not by Gazebo physics.** The shipped rule needs only "a motor without a prop keeps turning at ≥ 70 % of command", which still needs checking on a thrust stand (Track B test plan).
- **The Gazebo motor model has no rotor inertia reaction, no ESC braking and no prop-imbalance vibration.** These are the cues a real IMU-only root cause would use. Here stop and prop loss differ to the IMU only by the onset shape, which is too close to separate reliably.
- **The model constants are oracle values from the Gazebo SDF** (geometry, motor time constants, drag), checked against flight data where identifiable. A real vehicle adds blade flapping, wind and vibration, so FD_DRAG and FD_THR need identifying from real healthy logs (`identify.py` and the replay exist for that), and 0.12 /min is a simulator number (sim-vs-real section).
- **Simulator delivery tail and actuation stalls** come from Gazebo's command delivery; I did not find their cause.
- **Only the x500 airframe (uprated) and only SITL.**
