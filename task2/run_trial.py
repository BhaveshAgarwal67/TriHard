#!/usr/bin/env python3
"""One Task 2 trial, no ROS: fresh PX4 SITL + Gazebo (x500_fdi), MAVLink offboard flight phase, scripted motor
fault at a random time, onboard detection by the PX4 module fault_detector, .ulg kept.

  .venv/bin/python task2/run_trial.py --phase hover --fault stop --motor 2
  .venv/bin/python task2/run_trial.py --phase forward --fault partial --severity 0.5 --motor 3 --gui
  .venv/bin/python task2/run_trial.py --phase healthy --minutes 11          # false-alarm flight, no fault
  .venv/bin/python task2/run_trial.py ... --param FD_THR=0.15 --param FD_MATCH=1

Flight phases (NED, PX4 offboard via SET_POSITION_TARGET_LOCAL_NED):
  hover    hold position at 10 m             forward  8 m/s north at 10 m
  climb    2 m/s up from 5 m                 descent  1.5 m/s down from 25 m
  yaw      hold position at 10 m, yaw rate 1.5 rad/s
The fault is injected at a uniformly random time 2.5..7.5 s into a 10 s phase segment.  Injection = gz message to
the fault injector in PX4's gz bridge (px4_gz_bridge_fault_injection.patch), plus a marker in the .ulg (MAV_CMD_USER_1 = 31010 -> vehicle_command: param1 = 1,
param2 = motor 1..4, param3 = fault type code, param4 = severity).  Detection and root cause are logged by the
module itself in motor_fault_status.  Results: task2/logs/<name>.{ulg,json,sim.log}
"""
import argparse
import json
import math
import os
import random
import shutil
import signal
import subprocess
import sys
import time

sys.path.append("/usr/lib/python3/dist-packages")        # Gazebo's python bindings (gz-transport, not ROS)
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402
from pymavlink import mavutil  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PX4 = os.environ.get("PX4_DIR", os.path.expanduser("~/PX4-Autopilot"))
ROOTFS = os.path.join(PX4, "build/px4_sitl_default/rootfs")
# shipped detector settings (= the module defaults); campaign.py --before overrides the model part
TUNED = dict(FD_THR=0.3, FD_PERSIST=3, FD_DELAY=4, FD_TAU_MOT=0.0125, FD_TAU_DN=0.025, FD_MATCH=1, FD_AIR_T=2.0,
             FD_KAPPA=0.4, FD_RC_RULE=1, FD_PROP_ETA=0.7, FD_CLS_T=0.5, FD_REARM_T=2.0, FD_RPM_EN=1, FD_SYNC=1,
             FD_GEOM=1, FD_LX=0.174, FD_LY=0.174, FD_KM=0.016, FD_DRAG=4.68e-6)
FAULT_CODE = {"none": 0, "stop": 1, "prop": 2, "partial": 3, "intermittent": 4}
START_ALT = {"hover": 10.0, "forward": 10.0, "yaw": 10.0, "climb": 5.0, "descent": 25.0, "healthy": 10.0}
# SET_POSITION_TARGET_LOCAL_NED type_mask: bits set = ignored  (1 x,2 y,4 z,8 vx,16 vy,32 vz,64-256 acc,1024 yaw,2048 yaw rate)
M_POS = 8 | 16 | 32 | 448 | 2048
M_VXY_Z = 1 | 2 | 32 | 448 | 2048
M_XY_VZ = 4 | 8 | 16 | 448 | 2048
M_POS_YAWRATE = 8 | 16 | 32 | 448 | 1024


class Trial:
    def __init__(self, a):
        self.a = a
        self.rng = random.Random(a.seed)
        self.mav = None
        self.pos = None            # NED
        self.t0 = time.monotonic()
        self.sp = (M_POS, (0, 0, -START_ALT[a.phase]), (0, 0, 0), 0.0, 0.0)
        self.events = []
        self.gz = Node()
        self.gz_pub = self.gz.advertise("/x500_fdi_0/fault", StringMsg)

    # ------------- sim lifecycle -------------
    def start_sim(self):
        if subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode == 0:
            sys.exit("PX4 already running - stop it first")
        env = dict(os.environ, SIM_MODEL="x500_fdi", FDI_SEED=str(self.a.seed))
        if not self.a.gui:
            env["HEADLESS"] = "1"
        # every detector parameter is set explicitly: PX4 only logs parameters that were used or set, and the module
        # starts after the logger, so defaults would be missing from the .ulg (needed by fdi_replay.py)
        params = dict(TUNED)
        params.update(dict(kv.split("=") for kv in self.a.param))
        for k, v in params.items():                    # PX4_PARAM_<NAME>=value is applied at boot
            env[f"PX4_PARAM_{k}"] = str(v)
        self.simlog_path = os.path.join(self.a.logdir, self.a.name + ".sim.log")
        self.simlog = open(self.simlog_path, "w")
        self.sim = subprocess.Popen(["bash", "-c", f"'{HERE}/run_sim.sh' < <(sleep infinity)"],
                                    stdout=self.simlog, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        t = time.monotonic()
        while "Ready for takeoff" not in open(self.simlog_path).read():
            if time.monotonic() - t > 120 or self.sim.poll() is not None:
                raise RuntimeError(f"PX4 did not become ready, see {self.simlog_path}")
            time.sleep(0.5)
        r = subprocess.run([os.path.join(PX4, "build/px4_sitl_default/bin/px4-fault_detector"), "start"],
                           cwd=ROOTFS, capture_output=True, text=True)
        self.log(f"fault_detector start: rc={r.returncode} {r.stdout.strip()} {r.stderr.strip()}")

    def stop_sim(self):
        if not hasattr(self, "sim"):
            return
        try:
            os.killpg(self.sim.pid, signal.SIGINT)           # PX4 closes the .ulg on SIGINT
            time.sleep(3)
            os.killpg(self.sim.pid, signal.SIGTERM)
            time.sleep(1)
            os.killpg(self.sim.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    # ------------- MAVLink -------------
    def log(self, s):
        line = f"[{time.monotonic() - self.t0:7.2f}] {s}"
        print(line, flush=True)
        self.events.append(line)

    def pump(self):
        while True:
            m = self.mav.recv_match(blocking=False)
            if m is None:
                return
            t = m.get_type()
            if t == "LOCAL_POSITION_NED":
                self.pos = (m.x, m.y, m.z, m.vx, m.vy, m.vz)
            elif t == "STATUSTEXT":
                self.log(f"PX4: {m.text}")

    def send_sp(self):
        now = time.monotonic()
        if now - getattr(self, "t_hb", 0) > 0.5:      # we are also the GCS (arming needs one, NAV_DLL_ACT)
            self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.t_hb = now
        mask, p, v, yaw, yaw_rate = self.sp
        self.mav.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self.t0) * 1e3) & 0xFFFFFFFF, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
            *p, *v, 0, 0, 0, yaw, yaw_rate)

    def cmd(self, c, *p):
        p = list(p) + [0] * (7 - len(p))
        self.mav.mav.command_long_send(1, 1, c, 0, *p)

    def run_for(self, dur, until=None):
        """Stream the current setpoint at 20 Hz for dur seconds (or until until() is true)."""
        t_end = time.monotonic() + dur
        while time.monotonic() < t_end:
            self.pump()
            self.send_sp()
            if until is not None and until():
                return True
            time.sleep(0.05)
        return False

    def connect_and_takeoff(self):
        self.mav = mavutil.mavlink_connection("udpin:0.0.0.0:14540", source_system=245)
        if self.mav.wait_heartbeat(timeout=30) is None:
            raise RuntimeError("no MAVLink heartbeat on udp 14540")
        self.run_for(1.0)
        # the x500 airframe sets NAV_DLL_ACT=2 (land on GCS loss) and the PX4_PARAM_ override does not stick
        self.mav.mav.param_set_send(1, 1, b"NAV_DLL_ACT", 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        self.run_for(1.0)
        for _ in range(20):
            self.cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 6)          # custom main mode 6 = offboard
            self.cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            hb = None
            t_hb = time.monotonic()
            while time.monotonic() - t_hb < 1.0:
                self.send_sp()
                m = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.05)
                if m is not None and m.get_srcComponent() == 1:
                    hb = m
            if hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED and (hb.custom_mode >> 16) & 0xFF == 6:
                break
        else:
            raise RuntimeError("could not arm in offboard")
        z0 = START_ALT[self.a.phase]
        self.log(f"armed in offboard, climbing to {z0} m")
        if not self.run_for(60, lambda: self.pos is not None and abs(-self.pos[2] - z0) < 0.3):
            raise RuntimeError("takeoff timeout")
        self.run_for(3.0)

    # ------------- phases -------------
    def set_phase(self, phase, z):
        if phase == "hover":
            self.sp = (M_POS, (self.pos[0], self.pos[1], -z), (0, 0, 0), 0.0, 0.0)
        elif phase == "forward":
            self.sp = (M_VXY_Z, (0, 0, -z), (8.0, 0, 0), 0.0, 0.0)
        elif phase == "forward_back":
            self.sp = (M_VXY_Z, (0, 0, -z), (-8.0, 0, 0), 0.0, 0.0)
        elif phase == "climb":
            self.sp = (M_XY_VZ, (self.pos[0], self.pos[1], 0), (0, 0, -2.0), 0.0, 0.0)
        elif phase == "descent":
            self.sp = (M_XY_VZ, (self.pos[0], self.pos[1], 0), (0, 0, 1.5), 0.0, 0.0)
        elif phase == "yaw":
            self.sp = (M_POS_YAWRATE, (self.pos[0], self.pos[1], -z), (0, 0, 0), 0.0, 1.5)

    def inject(self):
        a = self.a
        msg = StringMsg()
        msg.data = f"{a.fault} {a.motor}" + (f" {a.severity:.3f}" if a.fault == "partial" else "")
        self.gz_pub.publish(msg)
        self.cmd(31010, 1, a.motor, FAULT_CODE[a.fault], a.severity)       # .ulg marker (vehicle_command)
        self.log(f"INJECTED {msg.data} (phase {a.phase}, pos {[round(x, 1) for x in self.pos[:3]]}, "
                 f"v {[round(x, 1) for x in self.pos[3:]]})")

    def fault_trial(self):
        a = self.a
        t_f = self.rng.uniform(2.5, 7.5)
        self.t_fault_offset = t_f
        self.set_phase(a.phase, START_ALT[a.phase])
        self.log(f"phase {a.phase}, fault {a.fault} motor {a.motor} at +{t_f:.2f} s")
        self.run_for(t_f)
        self.inject()
        self.run_for(a.observe)

    def healthy_flight(self):
        """Cycle all phases without a fault for --minutes (false-alarm rate).  With --random-healthy the manoeuvres are
        drawn from the seed instead: random leg speed (4-10 m/s) and heading, yaw rate, climb/descent rate, durations."""
        t_end = time.monotonic() + 60 * self.a.minutes
        if self.a.random_healthy:
            rng = random.Random(self.a.seed)
            while time.monotonic() < t_end:
                kind = rng.choice(("hover", "leg", "leg", "yaw", "vert"))
                z = -self.pos[2] if self.pos else 10.0
                dur = rng.uniform(3, 10)
                if kind == "leg":
                    v, hdg = rng.uniform(4, 10), rng.uniform(0, 2 * math.pi)
                    self.sp = (M_VXY_Z, (0, 0, -z), (v * math.cos(hdg), v * math.sin(hdg), 0), 0.0, 0.0)
                    dur = rng.uniform(3, 7)
                elif kind == "yaw":
                    self.sp = (M_POS_YAWRATE, (self.pos[0], self.pos[1], -z), (0, 0, 0), 0.0, rng.choice((-1, 1)) * rng.uniform(0.5, 2.0))
                elif kind == "vert":
                    vz = rng.uniform(1.0, 2.0) if z > 15 else -rng.uniform(1.0, 3.0) if z < 8 else rng.choice((-1, 1)) * rng.uniform(1.0, 2.5)
                    self.sp = (M_XY_VZ, (self.pos[0], self.pos[1], 0), (0, 0, vz), 0.0, 0.0)
                    dur = rng.uniform(2, 4)
                else:
                    self.set_phase("hover", z)
                self.log(f"healthy(random): {kind} {dur:.1f} s sp={self.sp}")
                self.run_for(dur)
            return
        while time.monotonic() < t_end:
            for ph, dur in (("hover", 15), ("forward", 8), ("hover", 5), ("forward_back", 8), ("hover", 5),
                            ("yaw", 15), ("climb", 7), ("hover", 3), ("descent", 9), ("hover", 5)):
                z = -self.pos[2] if self.pos else 10.0
                self.set_phase(ph, z)
                self.log(f"healthy: {ph} {dur} s")
                self.run_for(dur)
                if time.monotonic() > t_end:
                    break


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--phase", choices=("hover", "forward", "climb", "descent", "yaw", "healthy"), default="hover")
    ap.add_argument("--fault", choices=tuple(FAULT_CODE), default="stop")
    ap.add_argument("--motor", type=int, default=1, help="PX4 motor 1..4")
    ap.add_argument("--severity", type=float, default=None, help="partial: remaining thrust fraction (default U(0.3,0.8))")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--observe", type=float, default=3.0, help="s to keep flying after the injection")
    ap.add_argument("--minutes", type=float, default=11.0, help="healthy flight length")
    ap.add_argument("--param", action="append", default=[], help="PX4 parameter NAME=value at boot (repeatable)")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--random-healthy", action="store_true", help="healthy flight with seeded random manoeuvres")
    ap.add_argument("--name", default=None)
    ap.add_argument("--logdir", default=os.path.join(HERE, "logs"))
    a = ap.parse_args()
    if a.seed is None:
        a.seed = random.randrange(1 << 30)
    if a.severity is None:
        a.severity = round(random.Random(a.seed + 1).uniform(0.3, 0.8), 3) if a.fault == "partial" else 0.0
    if a.phase == "healthy":
        a.fault = "none"
    a.name = a.name or time.strftime(f"{a.phase}_{a.fault}_m{a.motor}_%Y%m%d_%H%M%S")
    os.makedirs(a.logdir, exist_ok=True)

    if subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode == 0:
        sys.exit("PX4 is already running (a campaign or another trial?). Wait for it, or stop it: pkill -INT -x px4")
    tr = Trial(a)
    ok, err = False, None
    try:
        tr.start_sim()
        tr.connect_and_takeoff()
        tr.healthy_flight() if a.phase == "healthy" else tr.fault_trial()
        ok = True
    except Exception as e:  # keep the log of a failed trial
        err = repr(e)
        tr.log(f"ERROR {err}")
    finally:
        tr.stop_sim()
    logs = sorted((os.path.join(d, f) for d, _, fs in os.walk(os.path.join(ROOTFS, "log")) for f in fs if f.endswith(".ulg")),
                  key=os.path.getmtime)
    ulg = os.path.join(a.logdir, a.name + ".ulg")
    if logs and os.path.getmtime(logs[-1]) > tr.t0 - 5:
        shutil.copy(logs[-1], ulg)
    meta = dict(name=a.name, phase=a.phase, fault=a.fault, fault_code=FAULT_CODE[a.fault], motor=a.motor,
                severity=a.severity, seed=a.seed, t_fault_offset=getattr(tr, "t_fault_offset", None),
                params=a.param, ok=ok, error=err, ulg=os.path.basename(ulg) if os.path.exists(ulg) else None,
                events=tr.events)
    json.dump(meta, open(os.path.join(a.logdir, a.name + ".json"), "w"), indent=1)
    print(f"[trial] {'done' if ok else 'FAILED'}: {os.path.join(a.logdir, a.name)}.{{ulg,json}}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
