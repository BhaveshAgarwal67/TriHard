# Simulation vs real world

**Short answer:** on real Holybro X500 V2 flights, the healthy torque residual my detector sees is **about 60× larger at the median and 5–25× larger in the tails (p99.9 / p99)** than in my Gazebo SITL. It comes from two things I can't fully separate: vibration (ω̇ spectra 3–6 orders of magnitude above SITL) and model mismatch (the real thrust curves and motor dynamics differ from my simple fitted model). I measured three things:
- with the cleanest real noise, the shipped threshold (0.3 N·m) still detects 97.5 % of the faults at 0.10 false alarms/min, and 0.5 N·m detects all of them;
- with typical real noise, the shipped threshold latches permanently; it needs 0.8–1.2 N·m, at 93–150 ms mean latency;
- the first maths assumption I expect to break on hardware is the **state estimate in the spin**, followed by the **known actuator model** behind the residual (section 4).

> The real flight logs were made and uploaded by other people. They are not copied here: download them from the links below into `simreal/real_logs/` (ids in `simreal/ids.txt`).

All numbers below come from `simreal/real_vs_sim.py`, `simreal/robustness.py` and `simreal/rootcause_sensitivity.py`, using public PX4 Flight Review logs and my own Task 2 SITL logs.

## 1. Real flight data vs my simulation
**Data.** Five public **Holybro X500 V2** logs from [PX4 Flight Review](https://review.px4.io) (real hardware: Pixhawk 6C/6X, PX4 v1.16–1.18). These were picked from about 1,100 X500 V2 logs as the ones recorded with the high-rate profile (gyro and motors at 267–790 Hz). The candidates came from Flight Review's public log index (`https://review.px4.io/dbinfo`, filtered to X500 V2 airframes); a 40-log sample of the candidates is in `x500_candidates.json`, and the five logs used are in `real_logs/`:

| Log | Rate | Airborne |
|---|---|---|
| [4ccfe3cb](https://review.px4.io/plot_app?log=4ccfe3cb-f0d2-4409-817d-6bcc958a8640) | 666 Hz | 2.2 min |
| [72b9c2e1](https://review.px4.io/plot_app?log=72b9c2e1-8593-4210-9ce9-14548987dd3e) | 790 Hz | 1.9 min |
| [b2297d72](https://review.px4.io/plot_app?log=b2297d72-5ffb-4977-addc-42b63d69c6e3) | 667 Hz | 1.9 min |
| [d708485d](https://review.px4.io/plot_app?log=d708485d-729d-47b0-ae79-026bd05bf491) | 267 Hz | 11.0 min |
| [d7aa8abe](https://review.px4.io/plot_app?log=d7aa8abe-6a25-4da1-9b6e-5f8db279d20a) | 332 Hz | 1.7 min |

These are compared with the healthy part of 16 of my Task 2 campaign trials (every fifth) plus the 11-min SITL healthy flight.

**Method.** The real drones' mass, inertia and thrust curve are unknown, so the same identification is run on both:
1. Fit ω̇_j = a_j [B u(k−D)]_j + c_j per axis by least squares. Here u is PX4's own `actuator_motors`, B comes from the log's `CA_ROTOR*` parameters, and D is the best delay.
2. Normalise the residual by the signature of a *total loss of one rotor at hover*, s = |(a_x B_x1, a_y B_y1)| · u_hover.

**NSR = 1 means the healthy residual is as large as a dead motor.**

![real vs sim](real_vs_sim_residual.png)

| | Median NSR | p99 | p99.9 |
|---|---|---|---|
| **SITL** (17 flights, 14.1 min) | **0.003** | 0.08 | 0.73 (fast forward legs; this simple fit has no rotor-drag term) |
| **Real X500 V2** (5 flights, 18.7 min) | **0.15** | 2.0 | 4.0 |
| Real, without log 4ccfe3cb (4 flights, 16.5 min) | 0.12 | 0.78 | 1.18 |
| Cleanest real log (d708485d, 11 min) | 0.08 | 0.20 | 0.24 |
| Typical real logs (72b9c2e1, b2297d72) | 0.20–0.27 | 0.90–0.94 | 1.26–1.35 |
| **Ratio real / SITL** | **58×** | **24×** | **5×** |

**Method details.**
- Per log, the delay is searched from 0 to 60 ms (in 2 ms steps at that log's rate) and the motor lag from {10, 20, 40} ms.
- The best delays are 1.5–37.5 ms, and every real log chose a 10 ms lag.
- **Log 4ccfe3cb fits badly:** hover command 0.36 against 0.5–0.7 on the others, best delay 1.5 ms, median NSR 0.49. It probably has a different actuator mapping or payload, so it is shown separately and it dominates the pooled tail.

**Caveat on the method.** The fit on the real logs is simple: linear thrust in u, one first-order lag, no gyroscopic term, and a hover-based normalisation. In SITL that model fits to 0.3 %, but on a real drone part of the residual is the model's own error. So these ratios are an upper bound on pure sensor noise, and a fair estimate of what a detector with a *simple* model would see.

**Deviations I can point to:**
- **Vibration.** The real ω̇ spectra have peaks around 100, 140 and 250 Hz (rotor and blade-pass frequencies and their harmonics) at 10³–10⁶ times the SITL level. Gazebo's IMU has no vibration and the motor model has no imbalance.
- **Actuator timing differs per vehicle.** The best delay was 1.5–37.5 ms on the real logs, against 16–32 ms in most SITL flights.
- **Heavy vehicles run near saturation.** Two real logs hover at u ≈ 0.7, against 0.56 in SITL. They have less control margin, and the residual is larger in manoeuvres.

## 2. How my detector degrades
I replayed the **shipped onboard detector** on the 80 Task 2 campaign flights and the healthy flight, adding one effect at a time (`robustness.py`; the replay reproduces the onboard module on these logs). The real-noise rows add the healthy residual of a real flight as a time series, rescaled to this vehicle's signature (1.25 N·m).

![robustness](robustness.png)

| Effect added | Detected | Mean / worst latency [ms] | False alarms / min |
|---|---|---|---|
| none (shipped, SITL) | 100 % | 56 / 576 | 0.17 |
| gyro white noise 0.003 / 0.01 rad/s | 100 % / 98.8 % | 55 / 576, 53 / 576 | 0.17 / 0.14 |
| gyro bias 0.05 rad/s | 100 % | 56 / 576 | 0.17 |
| model thrust −15 % / +15 % (weak props, or battery sag: thrust ∝ V²) | 100 % | 56 / 576, 55 / 576 | 0.21 / 0.14 |
| model inertia −20 % / +20 % | 100 % | 59 / 580, 48 / 220 | 0.14 / 0.21 |
| **actuator delay 0 or 32 ms** instead of 16 ms | 98.8 % / 100 % | 47 / 180, 58 / 576 | **1.68 / 1.65** |
| **real residual noise, cleanest log** | **97.5 %** | 53 / 576 | 0.10 |
| … with FD_THR raised to 0.5 N·m | 100 % | 67 / 584 | 0.10 |
| … with FD_THR 0.8 | 100 % | 104 / 748 | 0.07 |
| **real residual noise, typical log** | **0 %** (permanently latched) | – | 2.78 |
| … with FD_THR 0.8 | 100 % | 93 / 864 | 0.55 |
| … with FD_THR 1.2 | 97.5 % (partial 90 %) | 150 / 1196 | 0.27 |

**What this means:**
- **Sensor noise and bias of a normal gyro don't matter.** The 30 Hz derivative filter and the 0.3 N·m threshold absorb them.
- **Thrust-curve and inertia errors barely matter now** that the geometry and drag are right; **the actuator delay does**: 16 ms off in either direction brings back 10× the false alarms. The delay and motor lag must be **re-identified on each real vehicle** (Track B test plan step 3, using `fdi_replay.py`).
- **Real vibration is the binding constraint.** On typical real logs it forces the threshold up to 65–100 % of a total-loss signature:
  - total losses (stop, prop) are still caught, at about 100–150 ms instead of 42–45 ms from the marker;
  - mild partial losses start to be missed;
  - **ESC RPM telemetry** (Track B) then becomes the main signal for partial faults, and gyro notch filters at the rotor frequency matter.
- **Delay budget.** Task 1 H2 showed the relaxed-hover LQR loses almost no altitude up to 25 ms of total delay, 0.21 m at 50 ms and 1.4 m at 100 ms, and crashes at 150 ms. Real-noise latencies of 100–150 ms would eat most of that budget.

**Root cause vs the ESC telemetry assumption** (`rootcause_sensitivity.py`): with the shipped rule, root cause stays at 100 % as long as a motor without its prop turns at ≥ 0.8× command in the telemetry (the simulation uses 1.2×); at 0.6× prop losses are called stops (Task 2b).

## 3. How the controller degrades
From Task 1d (MuJoCo, relaxed-hover LQR, the plant changed and the controller not; `task1/results/kpi_mismatch.md`, `kpi_delay_sweep.md`):

| Plant change | Altitude loss [m] | Max tilt [°] | Recovery [s] |
|---|---|---|---|
| nominal | 0.01 | 51 | 5.4 |
| yaw drag γ × 0.5 / × 2 | 0.01 / 0.01 | 50 / 53 | 5.3 / 5.6 |
| mass +15 % | 0.03 | 49 | 6.2 |
| **motor lag 60 ms (designed for 30)** | **0.12** | **66** | 7.0 |
| gyro noise × 5 | 0.01 | 51 | 5.3 |
| detection + switch delay 50 / 100 / 150 ms | 0.21 / 1.40 / crash | 69 / 84 / 90 | 7.1 / 8.6 / – |

**Motor response and total delay hurt the controller most; the yaw-drag and mass assumptions barely matter.** Task 1d H6 adds realistic state estimation: with a gravity-referenced attitude filter the LQR still recovers, but the tilt error drifts (4.0° after 60 s and growing); a velocity-aided filter levels off at 1.9°.

## 4. Which assumption breaks first on a real drone, and why
1. **"The attitude estimate is good."** I expect this to break first.
   - The relaxed-hover controller needs the thrust-axis direction to within a few degrees.
   - In the spin the accelerometer measures thrust along body z whatever the tilt, so it carries no tilt information; a filter that treats it as "up" drifts, and its gyro-bias integrator learns the error (Task 1d H6: 4.0° after 60 s and growing).
   - Magnetometer heading is meaningless in the spin, and any gyro scale-factor or misalignment error is multiplied by 15–20 rad/s.
   - A spin-aware attitude filter is needed before any controller tuning. H6 shows in simulation that a simple velocity-aided filter is enough for the spin itself; what it does not have is real vibration, accelerometer clipping and GPS latency. PX4's EKF2 was not tested in the spin.
2. **"The actuator model is known."**
   - The detector's residual, the LQR's thrust allocation and the delay compensator all assume f = k ω² with a known lag.
   - Section 2 shows a wrong delay brings the false alarms back (×10).
   - Section 3 shows doubled motor lag costs 12 cm and 15° of tilt.
   - Real thrust also drops with battery voltage (about 15 % from 4.0 to 3.7 V/cell) and depends on airspeed.
3. **"The rigid-body residual is clean."** Real vibration (section 1) puts the median noise floor at 8–28 % of a dead-motor signature on four of the five real logs (77 % on the fifth), and above 100 % at the peaks.
4. **"The gyro does not saturate."** At low yaw drag the spin approaches the 2000 °/s limit (Track B: 32 rad/s at γ = 0.006, ρ = 0.3). Above it, both the estimator and the residual are blind.

## 5. Gaps found inside the simulation itself
- **Gazebo's motor model has no rotor inertia reaction, ESC braking or prop imbalance.** These are the real IMU cues that could separate stop from prop loss without RPM telemetry.
- **Simulated actuation stalls.** Saturated commands occasionally reached the Gazebo physics ~100 ms late (the ground-truth body didn't move). That made 2 of the 4 SITL false alarms in the campaign (Task 2c).
- **The yaw drag γ is a simulation parameter.** In Gazebo it is set by the rotor-drag coefficient (identified 0.0125, derived 0.013). No datasheet gives it, and it sets the spin rate (Track B), so it has to be measured on a tether.
