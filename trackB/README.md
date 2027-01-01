# Track B: a quadrotor that can actually hover on three motors

**Design:** a Holybro X500 V2 frame (500 mm) with T-Motor AIR2216II KV920 motors, T1045 props, 4S, a 4-in-1 AM32 ESC with RPM telemetry, and a Pixhawk 6C.
- **Mass:** 1.58 kg all-up, **T/W 2.89**.
- **On three rotors:** the two loaded motors run at 60 % of maximum thrust, the spin is 14.5 rad/s (42 % of the gyro range), and flight time is about 17 min.
- **Cost:** about **$1,010**, or about $810 for the cheaper variant.

All numbers come from `trackB/sizing.py` (output in `trackB/sizing_output.txt`). It uses the manufacturer thrust table and the same relaxed-hover solver as Task 1b.

This airframe is deliberately the one the simulations fly. PX4's Gazebo `x500` is a model of the Holybro X500, and `task2/models/x500_fdi` is that model uprated to T/W 2.64, which is what Task 2 flew. In the earlier Gazebo three-rotor experiment , the same uprated model held altitude on three rotors, and the *commanded* thrusts matched the predicted equilibrium thrusts to within 1 %.

## 1. Physics first: how much thrust per motor?
At relaxed hover with rotor *i* dead (Task 1b):
- the opposite rotor gives ρ·f;
- the two adjacent rotors give f each;
- the thrust axis is tilted by the coning angle θ from vertical.

Vertical balance gives

```
(2 + ρ) f cos θ = m g     →     f = m g / ((2 + ρ) cos θ)
```

At ρ = 0.4 and θ ≈ 15°, **f ≈ 0.43 mg**, so the two loaded motors carry 86 % of the weight. Leaving 30 % of each motor's range for control (the LQR in Task 1d peaked at 6 % saturation, but the transient right after the failure needs more):

```
f_max ≥ 0.43 m g / 0.7 ≈ 0.61 m g    →    total T/W = 4 f_max / m g ≥ 2.45
```

The usual advice is at least 2.5 to 3. The stock x500 (T/W 1.69) fails this test: its loaded motors would need 95–106 % of f_max (`task1/equilibrium.py` with `x500_params()`).

## 2. Calculations
### Mass budget
| Item | Mass [g] | Source |
|---|---|---|
| Frame: Holybro X500 V2 (plates, arms, gear, rails) | 610 | Holybro spec |
| 4 × T-Motor AIR2216II KV920 (with cable) | 256 | T-Motor |
| 4 × T1045 propellers | 52 | T-Motor |
| 4-in-1 50 A AM32 ESC, 30 × 30 | 15 | estimate |
| Pixhawk 6C (plastic case) | 35 | estimate |
| M10 GPS + mast | 50 | estimate |
| Power module PM02, wiring, XT60, straps | 80 | estimate |
| SiK telemetry + ELRS receiver | 40 | estimate |
| Battery: Tattu 4S 5200 mAh 35C | 437 | listing |
| **Total** | **1575** | weight 15.45 N |

### Inertia
Motors are point masses (82 g each: motor, prop and mount) at (±0.177, ±0.177) m. The other 1.25 kg is treated as a 16 × 16 × 10 cm box:

```
J = m_b/12 · diag(b²+c², a²+c², a²+b²) + 4 m_m · diag(y², x², x²+y²)  =  diag(0.0139, 0.0139, 0.0258) kg m²
```

### Arm length
Wheelbase 500 mm means a 0.25 m arm. From the sweep in `sizing.py`, with frame mass +0.25 g per mm of arm. The yaw drag is **scaled with the arm**, because in the rotor-drag model γ = c_d r² Σ|ω_i| (`task1/model.py`), so γ ∝ arm²; γ = 0.0125 at 0.25 m:

| Arm [m] | Mass [kg] | γ [N·m·s] | J_zz | Coning tilt [°] | Spin [rad/s] | Spare roll torque [N·m] | 10" props fit |
|---|---|---|---|---|---|---|---|
| 0.18 | 1.51 | 0.0065 | 0.0156 | 5.5 | 25.9 | 0.64 | no |
| 0.22 | 1.55 | 0.0097 | 0.0211 | 10.3 | 18.0 | 0.74 | yes |
| **0.25** | **1.58** | **0.0125** | **0.0258** | **14.9** | **14.5** | **0.80** | yes |
| 0.30 | 1.63 | 0.0180 | 0.0351 | 23.8 | 11.0 | 0.83 | yes |
| 0.35 | 1.68 | 0.0245 | 0.0459 | 32.6 | 9.0 | 0.76 | yes |

**Reading the table:**
- **Longer arms add yaw drag, so the spin is slower** (r̄ ≈ κ f / γ, and γ ∝ arm²). Less spin means less gyroscopic stiffness, so the coning tilt grows quickly: 33° at 0.35 m. The spare torque stops growing because the thrust axis is tilted.
- **Shorter arms spin faster:** 26 rad/s at 0.18 m, 74 % of the 2000 °/s gyro range. 10" props no longer fit.
- **0.25 m sits between the two:** moderate spin (42 % of the gyro range) and moderate tilt. It is also the off-the-shelf frame.
- This sweep depends on the γ-scaling assumption. γ has to be measured on the tether (section 4).

### Motor, prop, cells: from the manufacturer thrust table
I used the T-Motor AIR2216II KV920 + T1045 bench table at 16 V (4S), in `sizing.py` and plotted below.
- **Required f_max ≥ 0.61 mg = 9.4 N ≈ 960 g per motor.**
- **The table gives 1332 g at 100 %, at 16 V.** A loaded 4S pack sits nearer 14.8 V, and thrust ∝ V², so about 1140 g, which is also below the prop's 1.2 kg rating.
- **f_max = 1140 g (11.2 N), so T/W = 2.89.**

Why this combination:
- **KV and cells:** KV920 on 4S spins the 10" prop at about 9900 rpm at full throttle (table), a tip speed of about 130 m/s, which is normal for this prop.
- **6S would run the motor past its 17 A peak;** a 3S version (KV1100+) gets heavier per gram of thrust.
- **Prop size:** a 10 × 4.5 prop has the best g/W in this frame size (about 8 g/W at hover, from the table). Bigger props would not fit the 500 mm frame.

![thrust table](thrust_table_operating_points.png)

### Operating points
From the table at γ = 0.0125, ρ = 0.4:

| Condition | Thrust per motor [g] | Throttle | Current per motor [A] |
|---|---|---|---|
| 4-motor hover | 394 | 46 % | 3.1 |
| 3-motor, loaded pair | 679 | 63 % | 6.2 |
| 3-motor, opposite | 272 | 36 % | 2.0 |

### ESC current
The two loaded motors are the worst case. At full throttle (recovery transient) a motor draws 16.4 A at 16 V, so the rating should be ≥ 1.5 × 16.4 ≈ 25 A per channel.
- The chosen **50 A 4-in-1** gives 3× margin. On a 500 mm frame its motor leads are long, about 25 cm, so extend them with twisted, equal-length wires and add a low-ESR capacitor. Four single AM32 ESCs on the arms are the alternative.
- The X500 ARF kit's 20 A ESCs give only 1.2×, so they're not recommended.
- The ESC must support **bidirectional DShot (RPM telemetry)**: Task 2 uses ESC speed for root cause (stop vs prop loss vs weak motor).

### Spin rate and gyro range
The spin rate depends on the yaw-drag coefficient γ, which isn't on any datasheet. The Gazebo x500 identification gave 0.0125, so the sweep covers 0.006–0.02:

![sizing](relaxed_hover_sizing.png)

**Findings:**
- **At γ = 0.0125:** r̄ = 14.5 rad/s, which is 42 % of the 2000 °/s (34.9 rad/s) gyro range.
- **Worst case, γ = 0.006 and ρ = 0.3:** r̄ = 32.4 rad/s, 93 % of the range. Spins near the limit are possible if the real drag is low, so **fly ρ ≥ 0.4**: a higher ρ lowers the spin, at the cost of slightly more thrust from the loaded pair.
- PX4 runs the Pixhawk 6C gyros (ICM-42688-P, BMI055) at ±2000 °/s.
- **Measure γ on the tether first** (Section 4).

### Flight time on three motors
```
I = 2 × 6.2 A + 2.0 A + 0.6 A (avionics) = 15.0 A    (2.9C on a 35C pack)
t = 5.2 Ah × 0.8 usable / 15.0 A = 16.7 min
```

**Check:** the same method gives 19.4 min for normal 4-motor hover. Holybro quotes about 18 min for the X500 V2 on 5000 mAh, so the table and mass budget are consistent to about 8 %.

## 3. Components and prices
Prices are US retailer listings seen on 2026-10-16 and change often; *est.* means I couldn't find a listing.

| Part | Choice | Price (USD) | Source |
|---|---|---|---|
| Frame | Holybro X500 V2 frame kit | 135.00 | [Holybro](https://holybro.com/products/x500-v2-kits) |
| Motors + props | T-Motor Air Gear 450II (4 × AIR2216II KV920, T1045 props; its 20 A ESCs kept as spares) | 129.99 | [T-Motor/LIGPower](https://www.ligpower.com/product/air-gear-450II-combo-set.html) |
| ESC (RPM telemetry) | SkyStarsRC Kramam 50A AM32 4-in-1 (DShot, RPM and current telemetry) | 64.99 | [WREKD](https://wrekd.com/products/skystarsrc-kramam-50a-3-6s-30x30-32bit-4in1-esc) |
| Flight controller | Holybro Pixhawk 6C (PX4) | 224.99 | [PyroDrone](https://pyrodrone.com/collections/holybro-products/availability_in-stock) |
| GPS | Holybro M10 | 57.99 | PyroDrone (same page) |
| Power module | Holybro PM02 | 25 *est.* | |
| Battery | Tattu 4S 5200 mAh 35C XT60 | 68.49 | [RaceDayQuads](https://racedayquads.com/products/tattu-14-8v-4s-5200mah-35c-lipo-battery-xt60) |
| Charger | ISDT Q6 Nano 200 W + 24 V supply | 39.99 + 30 *est.* | [RaceDayQuads](https://racedayquads.com/products/isdt-q6-nano-200w-8a-dc-2-6s-smart-charger-choose-your-color) |
| Radio | RadioMaster Pocket ELRS + RP1 V2 receiver | 77.99 + 32.00 | [Motion RC](https://motionrc.com/collections/radiomaster-rc-electronics/products/radiomaster-pocket-16-channel-elrs-transmitter-charcoal-hp0157-0054-m2), [rcdrone](https://rcdrone.top/collections/elrs-transmitter-receivers) |
| Telemetry | Holybro SiK V3 (pair) | 81.73 | [rcdrone](https://rcdrone.top/collections/telemetry-module) |
| Safety | Tether (paracord, ground anchor, swivel, carabiner) + spare props | 25 + 15 *est.* | |
| **Total** | | **≈ $1,008** | |

**Cheaper alternative, about $813 (−$195):**
- Pixhawk 6C Mini ($176.99) instead of the 6C.
- Drop the SiK radios; ELRS carries MAVLink telemetry.
- Use the Air Gear kit's own 20 A ESCs instead of the 4-in-1.

The cost is no RPM telemetry, so root cause falls back to IMU only. These are the same 20 A ESCs that section 2 rates "not recommended" (1.2× margin), so this variant is only for tethered and low-throttle testing, not for three-rotor flight at full load. Task 2 shows that still separates total loss from partial loss (99 % correct), but not stop from prop loss. The current margin also drops to 1.2×, so keep full-throttle time short.

For comparison, the **Holybro X500 V2 ARF kit** ($329: frame, 2216 KV920 motors, 20 A BLHeli_S ESCs, props) costs about the same as frame + Air Gear + 4-in-1 ($330). Its BLHeli_S ESCs can be reflashed with Bluejay for bidirectional DShot, but 20 A is the weak point.

## 4. Test plan: tether first, then height
1. **Bench, props off.**
   - Check motor order and direction, and set up the ESCs for bidirectional DShot; confirm `esc_status` shows RPM in QGC.
   - Run the PX4 module `fault_detector` and cut one ESC's signal or power with a small remote-controlled relay (props off). This reproduces a plant-side fault that PX4 doesn't know about, as in the Task 2 relay. Do **not** use `failure motor off` here: with `CA_FAILURE_MODE = 1` PX4's allocator removes the motor itself, which is a different signal from the one the detector was tuned on.
   - Check the detector's `motor_fault_status` in the log.
2. **Thrust stand,** one motor with prop.
   - Verify the thrust table at 14.8 V and the current draw.
   - Measure the motor time constant: this is where Task 2's 16 ms delay and asymmetric lag must be re-identified.
3. **Healthy flights, 10+ minutes, all phases.**
   - Record `.ulg` with the high-rate profile.
   - Re-tune FD_THR and FD_KAPPA offline with `task2/fdi_replay.py` (Task 2 shows real aerodynamic moments set the threshold floor).
   - Measure vibration and add notch filters.
4. **Tethered three-rotor test,** in an open field over a net or soft grass.
   - Short tether, about 2 m to a heavy ground anchor through a swivel, so the yaw spin doesn't wind it up.
   - Hover at 1 m, then kill one motor's ESC from an RC-driven relay.
   - The detector must report the right motor. **An onboard three-rotor controller does not exist yet:** this project only flew one in MuJoCo, and porting it into PX4 is the next step. Until then this stage tests detection only, with the tether catching the vehicle. **A second RC switch is the kill switch** (`MAN_KILL_SW`), always in the pilot's hand.
   - Measure the real spin rate (and so γ), the coning angle and the motor use. Compare them with Section 2.
5. **Untethered, low altitude (3–5 m),** with geofence and RTL off, and an observer at a safe distance.
   - Then 10 m, then failures in forward flight.
   - Progress only when the previous stage matched the prediction.
6. **Abort criteria:**
   - tilt > 60°;
   - spin > 30 rad/s (gyro margin);
   - battery below 3.6 V/cell under load, which cuts f_max by about 10 %.

**Safety:** LiPo bag, no flights over people, prop guards off (they change the aerodynamics), eye protection on the bench.
