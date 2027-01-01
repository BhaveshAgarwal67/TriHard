| Step | detected | mean / worst latency [ms] | isolation | false alarms, campaign (per min) | false alarms, unseen random flight (per min) |
|---|---|---|---|---|---|
| A: Task 1 detector (airframe geometry, no actuator model) | 79/80 | 44 / 176 | 100 % | 63 (1.98) | 50 (6.10) |
| B: + actuator model (16 ms delay, motor lag 12.5/25 ms, matched filter) | 80/80 | 49 / 196 | 100 % | 50 (1.57) | 45 (5.49) |
| C: + arm 2 s after takeoff | 80/80 | 49 / 196 | 100 % | 49 (1.68) | 45 (5.51) |
| D: + adaptive threshold (kappa 0.4) | 80/80 | 50 / 212 | 100 % | 49 (1.68) | 23 (2.82) |
| E: + vehicle rotor geometry (0.174 m, k_m 0.016) | 79/80 | 48 / 188 | 100 % | 5 (0.17) | 2 (0.25) |
| F: + rotor-drag moment (= shipped) | 80/80 | 55 / 576 | 100 % | 5 (0.17) | 1 (0.12) |
