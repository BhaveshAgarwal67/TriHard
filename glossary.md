# Glossary

| Term | Meaning in this report |
|---|---|
| **FLU / FRD, ENU / NED** | Body axes x-forward, y-left, z-up (MuJoCo, Task 1) or x-forward, y-right, z-down (PX4). World axes east-north-up or north-east-down. The PX4 module works in FRD/NED; the MuJoCo code in FLU/ENU |
| **f_i, f_max** | Thrust of rotor i, and its maximum [N] |
| **κ (kappa), k_m** | Reaction (yaw) torque per unit thrust of a rotor [m]; sign = spin direction |
| **B, b_i** | Allocation matrix mapping the four thrusts to total thrust and three torques; b_i is rotor i's torque column |
| **J, I_xz** | Inertia matrix about the centre of mass [kg m²]; I_xz is the product of inertia that couples roll and yaw on the Skydio X2 |
| **γ (gamma)** | Aerodynamic yaw damping, τ_z = −γ r [N m s]. Sets the spin rate on three rotors |
| **p, q, r** | Body angular rates about x, y, z [rad/s]; r is the spin (yaw) rate |
| **Relaxed hover / primary axis** | Mueller and D'Andrea's equilibrium on three rotors: the drone spins at a constant rate about an axis n̄ fixed in the body, and keeps that axis vertical on average, so it holds position while spinning |
| **ρ (rho)** | Thrust of the rotor opposite the failed one divided by the thrust of each adjacent rotor; the design choice of the relaxed-hover equilibrium |
| **Coning** | The small circular wobble of the body z-axis around the vertical during relaxed hover (the primary-axis tilt) |
| **LQR** | Linear-quadratic regulator; here linearised around the relaxed-hover equilibrium |
| **Yaw-free PD** | Attitude controller that only points the thrust axis and ignores heading (baseline) |
| **Torque residual r** | r = J ω̇ + ω × Jω − (B f̂ − γ r e₃): the torque the gyro says acts on the body, minus the torque the commanded thrusts should produce. Near zero when healthy; −d f̂_i b_i when rotor i loses a fraction d |
| **f̂ (f-hat)** | Thrust the detector expects: PX4's commanded thrust passed through the actuator model (delay plus lag) |
| **Isolation** | Deciding which motor failed (least-squares fit of r against each b_i) |
| **Root cause** | Deciding why: stop, prop loss, partial (weak motor) or intermittent |
| **η (eta), ESC speed ratio** | Measured rotor speed (ESC telemetry) divided by commanded speed: about 0 for a stop, above 1 for prop loss (unloaded motor), √s for a weak motor |
| **s, d** | Remaining thrust fraction of a partial fault (s), and lost fraction d = 1 − s |
| **Persistence** | The number of consecutive samples the statistic must stay above the threshold before a detection is declared |
| **Adaptive threshold (κ term)** | FD_THR + κ ‖[B(f_cmd − f̂)]_xy‖: the threshold rises while commanded torque is still "in flight" through the motors |
| **Matched filtering** | Passing the model torque through the same low-pass filter PX4 applies to ω̇, so filter lag cancels in r |
| **NSR** | Healthy residual divided by the residual a total rotor loss would cause at hover (sim-vs-real comparison) |
| **False alarm rate** | Detections per minute of healthy, airborne flight |
| **Detection latency** | Gyro-sample time of the detection minus the injection marker time in the `.ulg` |
| **SITL** | Software in the loop: real PX4 code running against a simulator (Gazebo) instead of hardware |
| **uORB, `.ulg`** | PX4's internal publish/subscribe messages, and its flight log format |
| **Offboard / direct actuator** | PX4 mode where an external program sends setpoints (position, or raw motor commands) |
| **EKF2** | PX4's state estimator (attitude, velocity, position) |
| **Bidirectional DShot, eRPM** | Digital ESC protocol in which the ESC reports motor speed back to the flight controller |
| **T/W** | Total maximum thrust divided by weight |
| **Injector** | The fault injector in PX4's gz bridge (`task2/px4_gz_bridge_fault_injection.patch`): changes the rotor speed sent to Gazebo for the faulty motor, after everything PX4 reads |
| **Simulator stall** | An alarm where Gazebo's ground-truth body did not respond to PX4's commands for ~100 ms; labelled from ground truth by the test harness only |
