# Step 0: Setup (verified 2026-10-15)

| Tool | Version / location | Status |
|---|---|---|
| OS | Ubuntu 24.04.4, x86_64 | |
| PX4 Autopilot | `~/PX4-Autopilot`, v1.17.0-alpha1-154-gd9a66b11ac, target `px4_sitl_default` | builds, flies in SITL |
| Gazebo | Harmonic (gz-sim 8.10.0), model `x500` | takeoff/hover/crash verified |
| QGroundControl | AppImage from the official download page, https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html, saved as `~/Downloads/QGroundControl-x86_64.AppImage`. Needs `libfuse2`; the user must be in the `dialout` group. Not included here (181 MB, freely available) | connects on UDP 14550 |
| MuJoCo | 3.16.0 (pip, `.venv`), model `models/skydio_x2` from MuJoCo Menagerie (Apache-2.0) | sim + EGL render verified |
| Log tools | pyulog 1.2.2, matplotlib, `setup/plot_ulg.py`; also https://review.px4.io | verified on crash log |
| ROS 2 | Jazzy is installed but **not used** | n/a |

## One-time setup

```bash
cd ~/TriHard
python3 -m venv .venv
.venv/bin/pip install mujoco numpy scipy matplotlib pyulog pymavlink pandas
cd ~/PX4-Autopilot && make px4_sitl
```

**Build gotcha:** if `make px4_sitl` fails with `file INSTALL cannot copy ... /usr/local/lib/libOpticalFlow.so: Permission denied`,
the OpticalFlow sub-project has picked up `/usr/local` as its install prefix (this happens after a CMake re-configure).
Point it back into the build tree instead of using sudo:

```bash
cmake -DCMAKE_INSTALL_PREFIX=$PWD/build/px4_sitl_default/OpticalFlow/install build/px4_sitl_default
make px4_sitl
```

## Run

```bash
# terminal 1: PX4 SITL + Gazebo (GUI). Use HEADLESS=1 for no GUI.
./setup/run_sitl.sh
# optional: QGroundControl, which auto-connects
~/Downloads/QGroundControl-x86_64.AppImage
# terminal 2: take off to 10 m, hover, kill motor 1, watch it crash
.venv/bin/python setup/crash_test.py --motor 1
# plot the newest .ulg (or pass a path)
.venv/bin/python setup/plot_ulg.py -o setup/results/my_run.png
# MuJoCo check (add --viewer for the interactive window)
.venv/bin/python setup/mujoco_smoke.py
```

You can also inject failures by hand from the `pxh>` shell: `failure motor off -i 1` and `failure motor ok -i 1`.

## How motor failure injection works in this PX4 version

`MAV_CMD_INJECT_FAILURE` (or `failure motor off -i N`) → commander `FailureInjector` sets `motor_stop_mask`
→ published in `failure_detector_status` → `ControlAllocator::check_for_motor_failures()` forces that motor's output to 0.

Two parameters must be set, and `run_sitl.sh` sets both through `PX4_PARAM_*` environment variables:
- `SYS_FAILURE_EN=1` enables injection. It is read once at boot, so changing it later needs a restart.
- `CA_FAILURE_MODE=1` makes the allocator apply the stop mask. With the default of 0 the command is ACKed but **silently ignored**.
  This was the first thing that went wrong during setup.

This only models a *complete stop*. It does not cover prop loss or partial thrust, which Task 2a needs.
For those, the PX4 tree also ships a Gazebo `MotorFailurePlugin` (`src/modules/simulation/gz_plugins/motor_failure`).

## Baseline results (starting point for Task 1d / Task 2)

**PX4 SITL, stock controller, motor 1 off at 9.5 m:** the drone flips upside down (roll wraps ±180°, max tilt 179.6°).
|p|, |q| and |r| reach about 30 rad/s, and it hits the ground about 1.5 s after injection.
- injection at t = 14.0 s after log start

![stock PX4 crash](results/stock_px4_motor1_crash.png)

**MuJoCo, X2 (1.325 kg, J = [[0.0367, 0, −0.0021], [0, 0.0254, 0], [−0.0021, 0, 0.0605]] kg m² in body axes), 4-rotor PD, rotor 1 cut at 2 m:**
the drone flips within about 0.8 s and is on the ground by about 1.1 s (max tilt 179°).

![MuJoCo crash](results/mujoco_smoke.png)

**Log tools:** the stock-crash log is plotted with `setup/plot_ulg.py` (plot above) and is uploaded to PX4 Flight Review: https://review.px4.io/plot_app?log=47503533-1573-42cc-8618-c060570c9452

