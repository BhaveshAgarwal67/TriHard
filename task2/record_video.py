#!/usr/bin/env python3
"""Gazebo recording of one Task 2 trial.

Runs an ordinary trial (run_trial.py, headless PX4 SITL + Gazebo), spawns a camera sensor into the Gazebo world, moves
it every frame so that it follows the drone at a fixed offset and looks at it, and writes the camera images to an mp4
from takeoff until a few seconds after the injection.  Labels come from the trial's own .ulg: the injection marker
(vehicle_command 31010) and the onboard detection (motor_fault_status).  Nothing here touches PX4 or the detector.

  .venv/bin/python task2/record_video.py --phase forward --fault prop --motor 1 --seed 3005
"""
import argparse
import math
import os
import subprocess
import sys
import threading
import time

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.append("/usr/lib/python3/dist-packages")        # Gazebo's python bindings (gz-transport)
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory  # noqa: E402
from gz.msgs10.image_pb2 import Image as GzImage  # noqa: E402
from gz.msgs10.pose_pb2 import Pose  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402
from pyulog import ULog  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.join(HERE, "..", ".venv", "bin", "python")
W, H, FPS = 1280, 720, 25
CAM_TOPIC = "/fdi_video/image"
CAMERA_SDF = f"""<sdf version="1.9"><model name="fdi_video_cam"><static>true</static><link name="link">
<sensor name="cam" type="camera"><update_rate>{FPS}</update_rate><always_on>true</always_on><topic>{CAM_TOPIC}</topic>
<camera><horizontal_fov>0.9</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>500</far></clip></camera></sensor></link></model></sdf>"""
FAULT_NAME = {1: "stop", 2: "propeller loss", 3: "partial loss", 4: "intermittent", 5: "total loss"}


def look_at(cam, tgt):
    d = np.asarray(tgt) - np.asarray(cam)
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))      # +pitch tilts the optical (x) axis down
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return (cy * cp, -sy * sp, cy * sp, sy * cp)            # (w, x, y, z) for roll = 0


class Recorder:
    def __init__(self, offset):
        self.node = Node()
        self.offset = np.array(offset)
        self.drone = None
        self.cam = None
        self.writer, self.stamps = None, []
        self.recording = False
        self.lock = threading.Lock()

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name == "x500_fdi_0":
                self.drone = np.array([p.position.x, p.position.y, p.position.z])

    def on_image(self, msg):
        if self.recording:
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            with self.lock:                         # raw frames go straight to disk (labels are added afterwards)
                if self.recording:
                    self.writer.append_data(img)
                    self.stamps.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec)

    def spawn(self):
        req = EntityFactory()
        req.sdf = CAMERA_SDF
        req.pose.position.x, req.pose.position.y, req.pose.position.z = -8, -8, 3
        ok, _ = self.node.request("/world/default/create", req, EntityFactory, Boolean, 5000)
        self.node.subscribe(Pose_V, "/world/default/pose/info", self.on_pose)
        self.node.subscribe(GzImage, CAM_TOPIC, self.on_image)
        return ok

    def follow(self, stop):
        """Move the camera to drone + offset (low-passed, so the view is steady) and point it at the drone."""
        while not stop.is_set():
            if self.drone is not None:
                tgt = self.drone + self.offset
                tgt[2] = max(tgt[2], 1.0)
                self.cam = tgt if self.cam is None else self.cam + 0.3 * (tgt - self.cam)
                q = look_at(self.cam, self.drone)
                req = Pose()
                req.name = "fdi_video_cam"
                req.position.x, req.position.y, req.position.z = self.cam
                req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = q
                self.node.request("/world/default/set_pose", req, Pose, Boolean, 200)
            time.sleep(0.04)


def labels(ulg):
    """Injection and onboard detection times (s, PX4 clock = simulation clock) from the trial's .ulg."""
    u = ULog(ulg, ["vehicle_command", "motor_fault_status"])
    T = {d.name: d.data for d in u.data_list}
    vc = T["vehicle_command"]
    k = np.flatnonzero((vc["command"] == 31010) & (vc["param1"] == 1))[0]
    t_inj, motor, code = vc["timestamp"][k] * 1e-6, int(vc["param2"][k]), int(vc["param3"][k])
    s = T["motor_fault_status"]
    ts = s["timestamp_sample"] * 1e-6
    det = np.flatnonzero((s["state"] >= 1) & (ts >= t_inj))
    cls = np.flatnonzero((s["state"] == 2) & (ts >= t_inj))
    return dict(t_inj=t_inj, motor=motor, code=code,
                t_det=ts[det[0]] if len(det) else None, m_det=int(s["motor"][det[0]]) if len(det) else None,
                t_cls=ts[cls[0]] if len(cls) else None, type=int(s["fault_type"][cls[0]]) if len(cls) else None)


def annotate(raw, stamps, L, title, out):
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 30)
        small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 24)
    except OSError:
        font = small = ImageFont.load_default()
    w = imageio.get_writer(out, fps=FPS, codec="libx264", quality=8, macro_block_size=8)
    for img, t in zip(imageio.get_reader(raw), stamps):
        im = Image.fromarray(img)
        d = ImageDraw.Draw(im)
        d.rectangle([0, 0, W, 44], fill=(20, 20, 20))
        d.text((14, 7), title, font=small, fill=(255, 255, 255))
        d.text((W - 190, 7), f"t = {t:6.2f} s", font=small, fill=(255, 255, 255))
        y = H - 50
        if L["t_cls"] is not None and t >= L["t_cls"]:
            d.rectangle([0, y - 4, W, H], fill=(20, 20, 20))
            d.text((14, y), f"root cause (onboard): {FAULT_NAME.get(L['type'], '?')}", font=font, fill=(120, 220, 120))
            y -= 50
        if L["t_det"] is not None and t >= L["t_det"]:
            d.rectangle([0, y - 4, W, y + 46], fill=(20, 20, 20))
            d.text((14, y), f"PX4 fault_detector: motor {L['m_det']} failed, "
                            f"{1e3 * (L['t_det'] - L['t_inj']):.0f} ms after injection", font=font, fill=(255, 210, 80))
            y -= 50
        if t >= L["t_inj"]:
            d.rectangle([0, y - 4, W, y + 46], fill=(20, 20, 20))
            d.text((14, y), f"injected: motor {L['motor']} {FAULT_NAME[L['code']]}", font=font, fill=(255, 110, 110))
        w.append_data(np.asarray(im))
    w.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", default="forward")
    ap.add_argument("--fault", default="prop")
    ap.add_argument("--motor", type=int, default=1)
    ap.add_argument("--seed", type=int, default=3005)
    ap.add_argument("--after", type=float, default=6.0, help="seconds recorded after the injection")
    ap.add_argument("--offset", type=float, nargs=3, default=(-4.5, -4.5, 2.0), help="camera offset from the drone [m]")
    a = ap.parse_args()
    name = f"{a.phase}_{a.fault}_m{a.motor}"
    vdir = os.path.join(HERE, "video")
    trial = subprocess.Popen([PY, "-u", os.path.join(HERE, "run_trial.py"), "--phase", a.phase, "--fault", a.fault,
                              "--motor", str(a.motor), "--seed", str(a.seed), "--name", name, "--logdir", vdir,
                              "--observe", str(a.after + 2)],
                             stdout=subprocess.PIPE, text=True)
    rec, stop = Recorder(a.offset), threading.Event()
    t_inj = None
    for line in trial.stdout:
        print(line, end="", flush=True)
        if "fault_detector start" in line:
            print(f"[video] camera spawned: {rec.spawn()}", flush=True)
            threading.Thread(target=rec.follow, args=(stop,), daemon=True).start()
            rec.writer = imageio.get_writer(os.path.join(vdir, name + "_raw.mp4"), fps=FPS, codec="libx264", quality=9,
                                            macro_block_size=8)
            rec.recording = True
        if "INJECTED" in line:
            t_inj = time.time()
        if t_inj is not None and time.time() - t_inj > a.after:
            break
        if t_inj is not None:
            while time.time() - t_inj < a.after:
                time.sleep(0.05)
            break
    with rec.lock:
        rec.recording = False
        rec.writer.close()
    stop.set()
    for line in trial.stdout:                       # let the trial finish and save its .ulg
        print(line, end="", flush=True)
    trial.wait()
    stamps = rec.stamps
    print(f"[video] {len(stamps)} frames, sim time {stamps[0]:.1f}..{stamps[-1]:.1f} s", flush=True)
    L = labels(os.path.join(vdir, name + ".ulg"))
    title = f"PX4 SITL + Gazebo, x500: {a.phase} flight, motor {a.motor} {FAULT_NAME[L['code']]} (Task 2)"
    out = os.path.join(vdir, name + ".mp4")
    annotate(os.path.join(vdir, name + "_raw.mp4"), stamps, L, title, out)
    os.remove(os.path.join(vdir, name + "_raw.mp4"))
    print(f"[video] {out}  injection t={L['t_inj']:.2f} s, detection t={L['t_det']}", flush=True)


if __name__ == "__main__":
    main()
