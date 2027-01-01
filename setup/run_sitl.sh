#!/usr/bin/env bash
# Launch PX4 SITL + Gazebo Harmonic (x500 quadrotor) with failure injection enabled.
#   ./setup/run_sitl.sh            # with Gazebo GUI
#   HEADLESS=1 ./setup/run_sitl.sh # no GUI (CI / benchmarks)
# MAVLink: QGC on udp 14550, scripts (pymavlink) on udp 14540.
set -euo pipefail
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"

export PX4_PARAM_SYS_FAILURE_EN=1   # enables `failure motor ...` / MAV_CMD_INJECT_FAILURE (read at boot)
export PX4_PARAM_CA_FAILURE_MODE=1  # allocator honours the injected motor-stop mask (0 = ignore it)
export PX4_PARAM_COM_RC_IN_MODE=4   # no RC required in sim
export PX4_PARAM_NAV_DLL_ACT=0      # no failsafe on GCS link loss
export PX4_PARAM_SDLOG_MODE=1       # log from boot until shutdown (.ulg in rootfs/log)
export PX4_PARAM_SDLOG_PROFILE=3    # default + estimator replay + high-rate topics

# PX4 must be built once (setup/README.md); this starts the built binary, like `make px4_sitl gz_x500` does, without
# re-running CMake (which would drop the Task 2 external module from the build)
export PX4_SYS_AUTOSTART=4001       # x500 airframe
export PX4_SIM_MODEL=gz_x500        # stock Gazebo x500
cd "$PX4_DIR/build/px4_sitl_default/rootfs"
exec ../bin/px4
