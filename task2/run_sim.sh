#!/usr/bin/env bash
# PX4 SITL + Gazebo Harmonic for Task 2 (no ROS): model x500_fdi (stock x500, motors uprated to 1250 rad/s, T/W 2.64,
# faults injected inside PX4's gz bridge, see px4_gz_bridge_fault_injection.patch) and the Task 2 logger topic list.  Started by task2/run_trial.py.
#   ./task2/run_sim.sh             # Gazebo GUI
#   HEADLESS=1 ./task2/run_sim.sh  # no GUI
# One-time prerequisite: PX4 built with task2/px4_gz_bridge_fault_injection.patch and the external module (task2/README.md).
set -euo pipefail
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
HERE="$(cd "$(dirname "$0")" && pwd)"

ln -sfn "$HERE/models/x500_fdi" "$PX4_DIR/Tools/simulation/gz/models/x500_fdi"
LOGTOPICS="$PX4_DIR/build/px4_sitl_default/etc/logging/logger_topics.txt"
mkdir -p "$(dirname "$LOGTOPICS")" && cp "$HERE/logger_topics.txt" "$LOGTOPICS"
trap 'rm -f "$LOGTOPICS"; pkill -f "gz sim.*default.sdf" 2>/dev/null || true' EXIT
export PX4_FDI_SEED="${FDI_SEED:-0}"  # intermittent-fault timing and ESC noise in the gz bridge injector

export PX4_SYS_AUTOSTART=4001          # stock x500 airframe (PX4 params unchanged) ...
export PX4_SIM_MODEL=gz_x500_fdi       # ... flying the uprated-motor Gazebo model
for i in 1 2 3 4; do export PX4_PARAM_SIM_GZ_EC_MAX$i=1250; done   # command 1.0 -> 1250 rad/s (model limit)
export PX4_PARAM_COM_RC_IN_MODE=4      # no RC in sim
export PX4_PARAM_COM_OF_LOSS_T=1.0
export PX4_PARAM_SDLOG_MODE=1          # log from boot (.ulg in rootfs/log)
export PX4_PARAM_SYS_FAILURE_EN=1

cd "$PX4_DIR/build/px4_sitl_default/rootfs"
../bin/px4
