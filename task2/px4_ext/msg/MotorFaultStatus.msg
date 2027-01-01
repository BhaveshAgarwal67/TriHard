# Onboard rotor-fault detection, isolation and root cause (Task 2, module fault_detector).
# Published once per gyro sample (vehicle_angular_velocity), logged at full rate.
uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # gyro sample this output belongs to

float32[3] residual       # torque residual r = J w_dot + w x J w - (B f_hat - gamma r e3)  [N m], body FRD
float32 stat              # decision statistic |r_xy| (after optional low-pass) [N m]

uint8 STATE_MONITORING = 0
uint8 STATE_DETECTED = 1  # failure reported + motor isolated, root cause pending
uint8 STATE_CLASSIFIED = 2
uint8 state

int8 motor                # isolated motor 1..4 (PX4 numbering), -1 = none
float32 loss_est          # least-squares estimate of the lost thrust fraction of that motor (0..1)
float32 rpm_ratio         # ESC speed / commanded speed of that motor (mean over the classification window), -1 = no ESC data

uint8 FAULT_NONE = 0
uint8 FAULT_STOP = 1
uint8 FAULT_PROP_LOSS = 2
uint8 FAULT_PARTIAL = 3
uint8 FAULT_INTERMITTENT = 4
uint8 FAULT_TOTAL_IMU_ONLY = 5   # thrust gone, stop vs prop not separable without ESC RPM
uint8 fault_type

uint64 t_detect           # gyro sample time of the detection (us)
uint64 t_classify         # time of the root-cause decision (us)
uint64 t_inject           # injection marker (vehicle_command 31010, param1 = 1) if one was received, else 0
int8 inj_motor            # injected motor from the marker (ground truth, for logging only)
uint8 inj_type            # injected fault type from the marker (same codes as fault_type)
float32 latency_ms        # t_detect - t_inject (ms), -1 if no marker

uint16 n_alarms           # detections since boot (false-alarm counting in healthy flight)
float32 compute_us        # wall time of this update (compute-cost KPI)
