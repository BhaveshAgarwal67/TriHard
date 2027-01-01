# Task 1: Research, maths and baseline benchmark

Everything in 1b and 1d can be reproduced with one command, and all numbers and plots below come from it:

```bash
cd ~/TriHard/task1 && ../.venv/bin/python run_benchmark.py | tee results/benchmark_log.txt   # about 12 min, writes task1/results/
#   --quick: the three main cases only (under a minute);  --estimation: H6 only (about 10 min)
```

| File | What it is |
|---|---|
| `model.py` | Parameters read from the MuJoCo Skydio X2 model; allocation matrix; Euler equation |
| `equilibrium.py` | Solves the relaxed-hover equilibrium (1b.4) |
| `controllers.py` | Stock PD, yaw-free PD, relaxed-hover LQR (1d) |
| `detector.py` | Torque-residual detector with least-squares isolation (1b.5) |
| `sim.py` | MuJoCo plant with explicit yaw drag, motor lag, faults and gyro noise |
| `estimator.py` | Simulated IMU / magnetometer / GPS and the attitude filters of H6 |
| `watch.py` | MuJoCo viewer and video recorder (three-rotor hover video) |
| `run_benchmark.py` | All runs, KPIs, plots and tables |

---

## 1b. Literature and maths

**Papers used:**
- **[M14]** Mueller & D'Andrea, ICRA 2014. Relaxed hover and the primary axis.
- **[S18]** Sun et al., RA-L 2018. INDI, high-speed flight despite the loss of a single rotor.
- **[S20]** Sun et al., T-RO (arXiv 2002.07837). INDI with the complete loss of two opposing rotors.
- **[N22]** Nan, Sun, Foehn, Scaramuzza, RA-L 2022. NMPC for fault-tolerant control.
- **[B23]** Beyer et al., JGCD 2023. Incremental passive FTC.
- **[L14]** Lanzon, Freddi, Longhi, JGCD 2014. Flight control after rotor failure.

**How [L14] and [B23] are used:** they are not inputs to the derivations below. They define the two designs this work is compared against. [L14] gives up yaw and controls a reduced attitude, the same idea as the yaw-free PD baseline in 1d. [B23] is *passive*: no detection, one robust controller. That is the alternative to the active detect-and-switch design used here, and it is why detection latency (Task 2) matters for this approach and not for theirs.
- **[F10]** Freddi, Longhi, Monteriù, ISIE 2010. Actuator fault detection.

### Notation

| Symbol | Meaning |
|---|---|
| W | World frame, z up |
| B | Body frame, z_B along thrust |
| p, v ∈ ℝ³ | CoM position and velocity in W |
| R ∈ SO(3) | Body-to-world rotation |
| ω = (p, q, r) | Body angular rate in B |
| f_i ≥ 0 | Thrust of rotor i |
| (x_i, y_i) | Rotor position relative to CoM in B |
| κ_i = ±κ | Reaction torque per newton of thrust, sign = spin direction |
| γ | Aerodynamic yaw damping |

**Vehicle:** Skydio X2 from MuJoCo Menagerie.
- m = 1.325 kg
- J = [[0.0367, 0, −0.0021], [0, 0.0254, 0], [−0.0021, 0, 0.0605]] kg m²
- Rotors at (±0.14, ±0.18) m
- κ = 0.0201 m, f_max = 13 N, so thrust-to-weight = 4.0

The inertia is read from the model's principal axes and rotated into B. It is **not** diagonal, and that matters below.

### 1. Rigid-body model

```
ṗ = v
m v̇ = R [0, 0, Σ f_i]ᵀ − m g e₃ − c v                       (translational drag c, small)
Ṙ = R [ω]×
J ω̇ = τ − ω × J ω
τ = [ Σ y_i f_i ,  −Σ x_i f_i ,  Σ κ_i f_i − γ r ]ᵀ
```

The torque terms come from three effects:
- **Roll and pitch:** each thrust f_i e_z applied at r_i gives r_i × f_i e_z = (y_i f_i, −x_i f_i, 0).
- **Yaw (reaction):** each rotor's drag on the air reacts on the body as κ_i f_i about z_B.
- **Yaw (damping):** −γ r models the extra rotor drag when the whole vehicle spins. This is [M14]'s model and the only yaw sink at steady state.

Rotor gyroscopic torques (rotor angular momentum) are neglected. [M14] includes them, and they shift the equilibrium slightly (see Limitations).

### 2. Control allocation, and what one dead rotor does to it

```
[T, τx, τy, τz]ᵀ = B f ,

      ⎡   1      1      1      1   ⎤        X2 numbers:  ⎡  1      1      1      1    ⎤
B  =  ⎢  y₁     y₂     y₃     y₄   ⎥                     ⎢ −.18   .18    .18   −.18   ⎥
      ⎢ −x₁    −x₂    −x₃    −x₄   ⎥                     ⎢  .14   .14   −.14   −.14   ⎥
      ⎣  κ₁     κ₂     κ₃     κ₄   ⎦                     ⎣−.0201 .0201 −.0201  .0201  ⎦
```

With all four rotors, B is 4×4 and invertible, so any wrench [T, τ] is reachable inside the actuator box. That is why nominal control uses f = B⁻¹[T, τ].

If rotor 1 dies, column 1 is zeroed. B′ = B[:, 2:4] is 4×3 of rank 3, so the reachable wrenches lie on a **3-D hyperplane** in the 4-D wrench space. Its normal is the left null vector of B′. Writing a = 0.14 and b = 0.18:

```
τx/b = f₂ + f₃ − f₄ ,   τy/a = f₂ − f₃ − f₄   ⇒   f₃ = (τx/b − τy/a)/2
τz = κ (f₂ − f₃ + f₄) = κ (T − 2 f₃)

⇒   τz = κ ( T − τx/b + τy/a )            (wrench constraint with rotor 1 dead)
```

**Conclusion:** once T, τx and τy are chosen, τz is fixed, so one degree of freedom has to go.

### 3. Why yaw must be given up

Hovering needs T ≈ mg. Holding attitude still (ω̇ = 0, ω = 0) needs τx = τy = 0. The constraint above then gives

```
τz = κ T = 0.0201 × 13.0 ≈ 0.26 N m  ≠ 0.
```

So with three rotors we **cannot** make the yaw torque zero while also balancing roll and pitch.

Equivalently: τz = 0 requires f₃ = T/2, but τx = τy = 0 requires f₃ = 0. These contradict for T > 0.

The yaw torque then spins the vehicle up until aerodynamic damping balances it, γ r̄ ≈ net reaction torque. So the drone **settles into a steady spin**. Of the four DOF (T, τx, τy, τz), yaw is the one to give up, for two reasons:
- Altitude needs T, and position needs the tilt of the thrust, which needs τx and τy.
- Yaw angle does not affect position.

**Relaxed hover / primary axis [M14].** Do not try to hold the body still. Instead, let it rotate at a **constant body-frame rate** ω̄ about a body-fixed unit vector n̄ (the *primary axis*) that points straight up in the world:
- Since ω̄ ∥ n̄ and n̄ is world-fixed, the body spins about the vertical.
- The thrust axis z_B is tilted from n̄ by a small fixed angle, so it **cones** around the vertical. Its horizontal component averages to zero over one revolution, and its vertical component (Σf) n̄_z carries the weight.
- Steady rotation is allowed only if the Euler equation balances: ω̄ × Jω̄ = τ(f̄, ω̄). The **gyroscopic term absorbs a constant non-zero roll/pitch torque**. That is exactly what lets the opposite rotor (rotor 3) carry non-zero thrust, giving control margin.

To steer, the controller tilts the **primary axis** (the average thrust direction), not the body.

### 4. The equilibrium (computed for the X2)

**Unknowns:** f_adj (the two rotors next to the dead one), f_opp = ρ f_adj, and ω̄ = (p̄, q̄, r̄). The thrust ratio ρ is a design choice, so for each ρ there are 4 equations in 4 unknowns:

```
ω̄ × J ω̄ = τ(f̄, ω̄)                      (3 eqs)
(Σ f̄) · |r̄| / |ω̄| = m g                (1 eq, n̄_z = |r̄|/|ω̄|)
```

**Closed form for a symmetric vehicle** (J diagonal, |p̄|, |q̄| ≪ r̄). Rotor 1 dead, f₂ = f₄ = f, f₃ = ρf:

```
f   ≈ m g / (2 + ρ)
r̄   ≈ κ (2 − ρ) f / γ                           (yaw: reaction torque = damping)
q̄   ≈  b ρ f / ( r̄ (I_zz − I_yy) )              (x-row: q r (Izz − Iyy) = τx = bρf)
p̄   ≈ +a ρ f / ( r̄ (I_zz − I_xx) )              (y-row: p r (Ixx − Izz) = τy = −aρf)
```

**Exact solution for our non-symmetric X2** (`equilibrium.py`, fsolve, residual < 1e-12), γ = 7.5e-3 N m s:

| ρ | f_adj [N] | f_opp [N] | p̄, q̄, r̄ [rad/s] | \|ω̄\| [rad/s] ([°/s]) | angle(n̄, z_B) | r̄ closed form |
|---|---|---|---|---|---|---|
| 0.00 | 6.52 | 0.00 | −3.05, 0.00, 34.97 | 35.1 (2011) | 4.99° | 34.8 |
| 0.25 | 5.79 | 1.45 | −1.78, 0.30, 24.29 | 24.4 (1396) | 4.24° | 27.1 |
| **0.50** | **5.21** | **2.60** | **−0.53, 0.80, 16.56** | **16.6 (951)** | **3.33°** | 20.9 |
| 0.75 | 4.77 | 3.58 | 0.64, 1.50, 12.26 | 12.4 (708) | 7.57° | 15.8 |
| 1.00 | 4.47 | 4.47 | 1.56, 2.18, 10.60 | 10.9 (627) | 14.19° | 11.6 |

![equilibrium](results/equilibrium.png)

What the numbers say:
1. **ρ = 0 hits the gyro limit.** With the opposite rotor idle, the spin rate reaches 35.1 rad/s = 2011 °/s, at the typical ±2000 °/s IMU limit. A controller that idles the opposite rotor flies at the edge of gyro saturation.
2. **The closed form overestimates r̄ by about 25% at ρ = 0.5.** The cause is the product of inertia I_xz = −0.0021 kg m², which the closed form ignores. The exact yaw row is

   ```
   (ω × Jω)_z = p q (I_yy − I_xx) − I_xz q r
   ```

   At ρ = 0.5, the term −I_xz q̄ r̄ = +0.028 N m carries about 18% of the 0.157 N m reaction torque.
3. **At ρ = 0 the spin axis tilts by 4.99° even though τx = τy = 0.** A torque-free steady spin must be about a principal axis, and I_xz tilts the principal z-axis by ½·atan(2I_xz/(I_zz − I_xx)) = 4.99°.
4. **Front-rotor failures spin faster.** For a dead front rotor (3 or 4), q̄ changes sign, so the I_xz term flips sign. The equilibrium then spins faster: 27.1 rad/s at ρ = 0.5 against 16.6 for a rear rotor. Changing ρ or the split between the adjacent rotors only moves it within 22–31 rad/s. **The same airframe has an easy and a hard failure side.**
5. **Design choice: ρ = 0.5.** It gives the smallest primary-axis tilt for rotor 1, keeps all three rotors far from both limits (2.6–5.2 N of 0–13 N), and keeps |ω| at about half the gyro range. 1d tests this choice (H3).

**Linearisation for the LQR.** State x = [δω (3), δn_xy (2)], where n is the desired thrust direction from the position loop expressed in B. Input u = δf of the three live rotors. A world-fixed vector seen from the rotating body evolves as ṅ = −ω × n. Linearising about (ω̄, n̄, f̄):

```
δω̇ = −J⁻¹( [ω̄]× J − [Jω̄]× + γ e₃e₃ᵀ ) δω + J⁻¹ B_τ,live δf
δṅ = [n̄]× δω − [ω̄]× δn                    (x, y rows; n_z from |n| = 1)
```

The code computes A and B by finite differences of the full nonlinear model:
- **Open-loop poles:** −0.14 (slow yaw mode, γ/I_zz) and two lightly damped pairs at ±15.9j and ±16.6j. These are the nutation and precession of the spinning body, with frequency ≈ |ω̄|.
- **Controllability:** rank 5.
- **LQR:** Q = diag(1, 1, 0.05, 40, 40), R = 0.5·I. This weights primary-axis error heavily and yaw rate weakly, since yaw is given up.
- **Closed-loop poles:** −12.9 ± 16.0j, −2.2 ± 16.7j, −0.3.

### 5. Detection maths (chosen method: angular-acceleration / torque residual)

The idea follows [F10] (residual on the rotational dynamics) and is in the same spirit as INDI [S18], which also uses measured angular acceleration.

```
ω̇_m(k)  = LPF_40Hz( (ω_gyro(k) − ω_gyro(k−1)) / Δt )             (filtered numerical derivative)
f̂(k)    = f̂(k−1) + Δt/(τ_m+Δt) · (f_cmd(k) − f̂(k−1))              (commanded thrust through known motor lag)
r(k)    = J ω̇_m − ( B_τ f̂ − ω × Jω − γ r e₃ )                       [N m]
```

**Healthy:** r ≈ 0 plus noise and model error.

**Fault:** if rotor i loses a fraction d of its thrust, then r ≈ −d f̂_i b_i, with b_i = (y_i, −x_i, κ_i), the i-th torque column of B. **The direction of r identifies the rotor, and its magnitude gives d.** This is the basis for root-cause estimation in Task 2.

**Decision rule:**
- Declare a fault if ‖r_xy‖ > η for N = 5 consecutive samples (10 ms at 500 Hz).
- Isolate on the window-averaged residual r̄:

  ```
  d̂_i = −(b_iᵀ r̄) / (f̂_i ‖b_i‖²),     î = argmin_i ‖ r̄ + d̂_i f̂_i b_i ‖ .
  ```

**Threshold η = 0.2 N m**, chosen from measurements:
- At hover, a lost rotor gives ‖r_xy‖ = f̂‖b_xy‖ = 3.25 N × 0.228 m = 0.74 N m.
- The largest healthy residual during aggressive 2 m position steps was 0.11 N m at 0.003 rad/s gyro noise and 0.29 N m at 0.01 rad/s.
- So η = 0.2 sits between the healthy envelope and the fault signature. At high noise it has to rise (H5).

---

## 1d. Baseline benchmark

### Setup
- **Plant (`sim.py`):**
  - MuJoCo 3.16, Skydio X2, RK4 at 500 Hz.
  - MuJoCo's own fluid model is **off**: its inertia-box drag goes numerically unstable at relaxed-hover spin rates, which I tested.
  - Explicit yaw damping γ = 7.5e-3 N m s (assumed, swept in H4) and linear drag 0.25 N s/m.
  - First-order motor lag τ_m = 30 ms; gyro noise σ = 0.003 rad/s per sample.
- **Scenario:** hover at 3 m, rotor 1 (rear-right) stops completely at t = 3 s, run to t = 15 s.
- **Switching:** every case flies the stock controller until our detector fires, then switches. Here the detector fired after 12 ms with the correct rotor in every run.
- **Controllers (`controllers.py`):**
  1. **Stock PD:** SO(3) geometric attitude PD with yaw hold, 4×4 inverse allocation. This is what PX4 does by default.
  2. **Yaw-free PD:** reduced-attitude PD that points z_B along a_des, with a 3×3 allocation for [T, τx, τy] and an ω×Jω feed-forward.
  3. **Relaxed-hover LQR:** [M14]'s primary-axis controller from 1b, at ρ = 0.5.
- **Outer loop:** both fault controllers share the same position PD, with the xy gains reduced to 0.6 / 1.2 (justified under H1).

**KPIs** (definitions in `run_benchmark.py: kpis()`), all from the fault time t_f:

| KPI | Formula |
|---|---|
| Altitude loss | z(t_f) − min z |
| Max tilt | max acos(e₃·z_B) |
| Horizontal drift | max \|p_xy − p_xy(t_f)\| |
| Time to recover | First time after which \|p − p_ref\| < 0.5 m for the rest of the run |
| Spin rate | Mean \|ω\| over the last 2 s |
| Saturation | Fraction of post-fault samples with a live rotor at 0 or f_max |
| Crash | CoM < 0.1 m, or z_B pointing down |

### Main result

| Controller | Alt loss [m] | Max tilt [°] | Drift [m] | Recover [s] | Spin [rad/s] | Detect [ms] | Saturated | Outcome |
|---|---|---|---|---|---|---|---|---|
| Stock PD (4 rotors, yaw hold) | 3.00 | 179.7 | 0.75 | n/a | 0 | 12 (rotor 1 ✓) | 98% | **crash**: z_B points down after 0.57 s, hits the ground after 1.0 s |
| Yaw-free PD (3 rotors, z_B → a_des) | 2.80 | 83.7 | 45.1 | n/a | 12.7 | 12 (rotor 1 ✓) | 46% | survives, but falls to 0.2 m and wanders |
| **Relaxed-hover LQR (primary axis)** | **0.01** | 51.1 | 3.95 | **5.4** | 16.0 (theory 16.6) | 12 (rotor 1 ✓) | 6% | **recovers and hovers, spinning** |

![compare](results/compare.png)

Time-series plots (position, attitude, body rates, rotor thrusts) are in `results/timeseries_{stock,yawfree,lqr}.png`. The ±1.5 s zoom around the failure is in `*_zoom.png`.

![lqr](results/timeseries_lqr.png)

**Reading the LQR plot:**
- Rotor 1 drops to 0 at the fault.
- Rotor 3 is repeatedly driven to 0 between 0.26 and 0.70 s after the fault. The LQR uses it to create the yaw torque that starts the spin.
- r ramps towards 16 rad/s with the predicted time constant I_zz/γ ≈ 8 s.
- Rotor thrusts settle at 5.27 / 2.51 / 5.24 N, close to the computed 5.21 / 2.60 / 5.21 N.
- The 51° transient tilt happens in the first second, while r is still small and there is little gyroscopic stiffness. The LQR was linearised at r̄ = 16.6 rad/s, so this is the far-from-linearisation regime. Gain scheduling on measured r is the obvious next step.

![detector](results/detector_residual.png)

The residual jumps to (0.52, −0.42) N m against the predicted −f₁b₁ = (0.58, −0.46) N m. It is declared after 12 ms (motor lag + 40 Hz filter + 5-sample persistence) and isolated correctly. It decays once the fault controller commands rotor 1 to zero, because model and plant then agree.

### Hypotheses tested

**H1: does it matter which rotor fails?** Yes, because of I_xz (1b.4, point 4).

| Failed rotor | Alt loss [m] | Max tilt [°] | Drift [m] | Recover [s] | Spin [rad/s] | Detected as |
|---|---|---|---|---|---|---|
| 1 (rear) | 0.01 | 51 | 3.95 | 5.4 | 16.0 | 1 ✓ |
| 2 (rear) | 0.01 | 51 | 3.96 | 5.4 | 16.0 | 2 ✓ |
| 3 (front) | 0.16 | 77 | 7.99 | 7.5 | 23.5 | 3 ✓ |
| 4 (front) | 0.17 | 77 | 8.00 | 7.5 | 23.5 | 4 ✓ |

- With the nominal position gains (2.0 / 2.5), the front-rotor cases went into a **limit cycle**: 37% saturation, never recovered. To reproduce, set `FAULT_KP, FAULT_KD` in `controllers.py` to the nominal gains.
- **Hypothesis:** the outer loop asks the primary axis to move faster than the slow precession dynamics allow, which saturates the rotors.
- **Test:** halving the xy bandwidth to kp = 0.6, kd = 1.2 → front-rotor recovery in 7.5 s with 9% saturation. Rear-rotor recovery slowed from 4.0 to 5.4 s.
- **Accepted:** one gain set for all four cases.

**H2: what detection latency can we afford?** I used an ideal detector with a fixed delay (`delay_sweep.png`).

| Delay [ms] | 0 | 25 | 50 | 100 | 150 | 200 | 300 |
|---|---|---|---|---|---|---|---|
| LQR alt loss [m] | 0.01 | 0.02 | 0.21 | 1.40 | 1.95 ✗ | 2.01 ✗ | 2.71 ✗ |
| Yaw-free PD | 2.79 | ✗ | 2.79 | ✗ | ✗ | ✗ | ✗ |

✗ = crash. **Budget: ≤ 50 ms at 3 m altitude.** This becomes the Task 2 detection requirement. The yaw-free PD is not reliable at any delay: it survives some delays (0 and 50 ms) and crashes at others (25 ms and ≥ 100 ms). Its survival depends chaotically on the delay because it flies with a rotor at the 0 N limit.

![delay](results/delay_sweep.png)

**H3: is ρ = 0.5 the right equilibrium?**

| ρ | Alt loss [m] | Max tilt [°] | Drift [m] | Recover [s] | Spin [rad/s] | Saturated |
|---|---|---|---|---|---|---|
| 0.25 | 0.00 | 33 | 1.6 | 6.3 | 22.9 | 30% |
| **0.50** | 0.01 | 51 | 4.0 | **5.4** | 16.0 | **6%** |
| 0.75 | 0.40 | 71 | 7.6 | 7.0 | 12.1 | 8% |
| 1.00 | 2.95 | 108 | 8.7 | n/a | 10.8 | crash |

These results match the maths:
- **Small ρ:** the opposite rotor flies near 0 N, so it saturates (30%) and the spin approaches the gyro limit.
- **Large ρ:** less spin means less gyroscopic stiffness, and the primary axis tilts further from z_B (14° at ρ = 1), until it is no longer controllable.
- **ρ = 0.5** is the best overall trade-off. ρ = 0.25 transients are smaller but it saturates 5× more.

**H4: robustness to model error** (controller designed for nominal, plant changed):

| Plant change | Alt loss [m] | Drift [m] | Recover [s] | Spin [rad/s] |
|---|---|---|---|---|
| nominal | 0.01 | 3.95 | 5.4 | 16.0 |
| γ × 0.5 | 0.01 | 3.91 | 5.3 | 19.4 |
| γ × 2 | 0.01 | 4.04 | 5.6 | 11.5 |
| mass +15% | 0.03 | 5.05 | 6.2 | 16.7 |
| motor lag 60 ms (designed for 30) | 0.12 | 7.75 | 7.0 | 16.1 |
| gyro noise × 5 | 0.01 | 3.76 | 5.3 | 16.0 |

- **γ, the parameter I trust least, barely matters.** It changes only the spin rate. This is important because I assumed it rather than identifying it.
- **Motor lag is the most damaging mismatch**, which points to what would break first on hardware.

**H5: detector threshold vs noise** (`detector_tuning.md`):
- **Healthy-flight test:** 3 seeds × 30 s of aggressive 2 m steps, giving 90 s healthy per setting.
- **Partial-loss test:** 50% thrust loss on rotor 1, 3 seeds.

| Gyro noise [rad/s] | η [N m] | False alarms (in 90 s) | Max healthy residual [N m] | 50% loss: latency | Isolation | d̂ |
|---|---|---|---|---|---|---|
| 0.003 | 0.1 | 0 | 0.11 | 12 ms | 3/3 | 0.33 |
| 0.003 | **0.2** | 0 | 0.11 | 14 ms | 3/3 | 0.38 |
| 0.003 | 0.4 | 0 | 0.11 | 70 ms | 3/3 | 0.52 |
| 0.01 | 0.1 | 3 | 0.41 | (false alarm first) | 0/3 | n/a |
| 0.01 | **0.2** | 0 | 0.29 | 15 ms | 3/3 | 0.39 |
| 0.03 | 0.2 | 3 | 0.89 | (false alarm first) | 1/3 | n/a |
| 0.03 | 0.4 | 1 | 0.87 | 65 ms | 3/3 | 0.61 |

**Trade-off:**
- At noise ≤ 0.01 rad/s, η = 0.2 N m gives zero false alarms and about 15 ms latency, well inside the 50 ms budget.
- At 0.03 rad/s (which a vibrating real airframe can reach), the threshold must double. Latency then rises to about 65 ms, outside the 3 m budget.
- **Implication:** better filtering (or ESC RPM) is needed before real flight, rather than a higher threshold. This is the "tune one thing" item for Task 2c.

**H6: the controllers on an estimated state instead of the true state** (`task1/estimator.py`, `run_benchmark.py --estimation`, `kpi_estimation.md`):

*Why a spin needs thought.* A multirotor accelerometer measures the specific force f = Rᵀ(a − g): thrust and drag, not gravity. In relaxed hover the body precesses about the vertical at |ω| ≈ 16–26 rad/s, and f stays along z_B whatever the tilt, so it carries **no tilt information**. A filter that assumes "the accelerometer points up" (Mahony; PX4's `attitude_estimator_q` without acceleration compensation) pulls z_B towards vertical, which is the wrong attitude, and its gyro-bias integrator learns part of that error. Tilt is only observable through what it does to the velocity: a tilt error ε tilts the integrated thrust, d(v̂ − v)/dt = ε × (R f), and GPS velocity sees that. The IMU is also 5 cm from the X2's centre of mass, so at 20 rad/s it feels ω×(ω×r) ≈ 20 m/s².

*Setup.* Simulated sensors on the unchanged MuJoCo plant: gyro with bias (0.01 rad/s), 0.3 % scale error, noise and the 2000 °/s limit; accelerometer at the body origin (lever arm included); magnetometer; GPS position and velocity at 10 Hz (5 cm, 5 cm/s noise). Three complementary filters, all with exact quaternion integration of the gyro: (a) gravity-referenced Mahony; (b) velocity-aided: tilt corrected from the GPS-velocity innovation with δ = k (F̄ × δv)/|F̄|², F̄ the mean R f over the GPS interval; (c) (b) plus lever-arm compensation. The detector and the controllers then use (R̂, ω − b̂, p̂, v̂). Rotor *i* fails at 3 s, 25 s runs.

| Case (yaw damping γ) | Estimator | Max / last-5 s tilt error [deg] | Recovered (time) | Crash |
|---|---|---|---|---|
| rotors 1–2 (0.0075) | true state | 0.5 / 0.1 | yes (5.4 s) | no |
| | gravity-referenced | 4.0–4.3 / 2.0–2.2 | yes (4.9–5.2 s) | no |
| | velocity-aided + lever arm | 1.6–1.9 / 1.2–1.5 | yes (5.7–5.9 s) | no |
| rotors 3–4 (0.0075) | true state | 1.2 / 0.3 | yes (7.5 s) | no |
| | gravity-referenced | 7.1–8.3 / 4.3–4.7 | yes (7.9–9.0 s) | no |
| | velocity-aided + lever arm | 4.5–4.7 / 3.6–3.9 | yes (7.5–7.7 s) | no |
| rotor 1, faster spin (0.004, ≈ 30 rad/s) | true state | 0.4 / 0.2 | yes (7.0 s) | no |
| | gravity-referenced | 4.6 / 3.6 | yes (9.6 s) | no |
| | velocity-aided + lever arm | 3.6 / 2.8 | yes (7.1 s) | no |

![estimation error](results/estimation_tilt_error.png)

What it shows:
- **The 1d conclusions survive realistic estimation.** With either filter the LQR recovers from every single-rotor failure; recovery is up to 1.5 s slower (2.6 s with the gravity filter in the fast spin).
- **Over a longer flight the gravity filter keeps drifting; the velocity-aided one does not** (rotor 1, 60 s; end of `results/benchmark_log.txt`): tilt error at 10 / 30 / 60 s is 1.2 / 2.8 / **4.0°, still growing**, for the gravity filter, and 0.8 / 1.7 / **1.9°, levelled off**, for the velocity-aided filter. Switching off the gravity filter's gyro-bias integrator stops the drift (0.9 / 1.8 / 1.9°). That is the mechanism predicted above: in the spin the bias integrator steadily learns the gravity-assumption error as a "bias". A practical rule for any filter used after a rotor failure: freeze gyro-bias learning while |ω| is large.
- **The gravity assumption costs accuracy, and more so as the spin gets faster or the precession angle larger** (rotors 3–4 settle at a larger tilt): 4–8° error against 1.6–4.7° for the velocity-aided filter. The lever-arm term matters little at these rates (≤ 0.3°).
- **In a pilot run at γ = 0.003 the spin reaches the 2000 °/s gyro limit (~35 rad/s): every case fails, including the true state.** That is the hard limit (sim-vs-real, assumption 4), not the estimator.
- **So the spin itself does not prevent onboard estimation:** a simple velocity-aided filter tracks it to a few degrees. Whether PX4's EKF2 copes (accelerometer clipping, gating, rejection of GPS during the transient) was not tested. For context, the reference FTC papers also sidestep onboard estimation in their flights: [N22] used VICON at 400 Hz and [S18] used OptiTrack.

### Limitations (honest list)
- **Controllers fly on true state in the main 1d results;** H6 repeats the per-rotor case on a simulated sensor suite with a simple complementary filter and finds the same outcome (all recover, tilt error ≤ 8°). The sensor models are idealised (no vibration, no accelerometer clipping, GPS without latency), so H6 is still optimistic compared with a real flight.
- **Plant and design model share equations:** the MuJoCo plant uses the same explicit −γr yaw drag and first-order motor lag that the LQR and equilibrium assume. So "16.0 vs 16.6 rad/s" checks consistency, not physics. H4 perturbs these terms to test robustness.
- **Sim only:**
  - Rotor gyroscopic torques are not modelled.
  - Rotor thrust is an ideal force with first-order lag: no ground effect, no thrust-curve non-linearity, no battery sag.
  - γ is assumed (scaled so the spin is about 16 rad/s, comparable to the ~1200 °/s ≈ 21 rad/s reported for [S18]'s flights (IEEE Spectrum coverage of the paper; [S18] also used OptiTrack motion capture)); H4 shows the controller tolerates 2× error.
- **Benchmark scope:** one airframe (X2), hover-only failures in 1d. The detector was tested in manoeuvres (H5), but forward-flight failures are left to Task 2 in PX4 SITL.
- **LQR scope:** linearised at the equilibrium. The large transient tilt (51–77°) comes from switching on while r ≈ 0. Gain scheduling on r, or an INDI inner loop as in [S18], should shrink it (Track A).
- **Detector scope:** the residual assumes the motor-lag model is known. Our mismatch case (60 ms against 30 ms) did not trigger false alarms in hover, but this has not been checked in aggressive flight.
- **Ported to PX4:** the detector (Task 2). The controller is not; it runs only in MuJoCo.

### References
- [M14] M. W. Mueller, R. D'Andrea. *Stability and control of a quadrocopter despite the complete loss of one, two, or three propellers.* ICRA 2014.
- [S18] S. Sun et al. *High-speed flight of quadrotor despite loss of single rotor.* IEEE RA-L 2018.
- [S20] S. Sun et al. *Incremental nonlinear fault-tolerant control of a quadrotor with complete loss of two opposing rotors.* IEEE T-RO, arXiv:2002.07837.
- [N22] F. Nan, S. Sun, P. Foehn, D. Scaramuzza. *Nonlinear MPC for quadrotor fault-tolerant control.* RA-L 2022.
- [B23] Y. Beyer et al. *Incremental passive fault-tolerant control for quadrotors subjected to complete rotor failures.* JGCD 2023.
- [L14] A. Lanzon, A. Freddi, S. Longhi. *Flight control of a quadrotor vehicle subsequent to a rotor failure.* JGCD 2014.
- [F10] A. Freddi, S. Longhi, A. Monteriù. *Actuator fault detection system for a mini-quadrotor.* ISIE 2010.
- [Zhou26] *Rotor-failure-aware quadrotors flight in unknown environments.* IEEE TAES 2026, [arXiv:2510.11306](https://arxiv.org/abs/2510.11306).
- [Lee10] T. Lee, M. Leok, N. H. McClamroch. *Geometric tracking control of a quadrotor UAV on SE(3).* CDC 2010 (stock and attitude error).
- **Model:** Skydio X2 from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (Apache-2.0).

**Reused vs mine:**
- **Reused:** the MuJoCo X2 model (unchanged geometry and inertia), MuJoCo, SciPy (fsolve, CARE), the Lee SO(3) error formula, and Mueller's relaxed-hover concept.
- **Mine:** all code in `task1/`, the I_xz analysis, the residual detector, the KPI definitions and all experiments.
