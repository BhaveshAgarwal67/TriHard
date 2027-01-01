| case | mismatch | alt_loss_m | max_tilt_deg | drift_m | t_recover_s | spin_rad_s | detect_ms | rotor_detected | saturated_pct | crashed |
|---|---|---|---|---|---|---|---|---|---|---|
| lqr | nominal | 0.01 | 51.13 | 3.95 | 5.41 | 15.95 | 12.00 | 1 | 5.75 | False |
| lqr | gamma x0.5 | 0.01 | 50.28 | 3.91 | 5.33 | 19.39 | 12.00 | 1 | 5.72 | False |
| lqr | gamma x2 | 0.01 | 52.82 | 4.04 | 5.56 | 11.46 | 12.00 | 1 | 5.83 | False |
| lqr | mass +15% | 0.03 | 48.92 | 5.05 | 6.24 | 16.70 | 12.00 | 1 | 7.38 | False |
| lqr | motor lag 60 ms (designed 30) | 0.12 | 66.14 | 7.75 | 6.97 | 16.06 | 12.00 | 1 | 9.05 | False |
| lqr | gyro noise x5 | 0.01 | 50.99 | 3.76 | 5.33 | 15.95 | 10.00 | 1 | 5.83 | False |
