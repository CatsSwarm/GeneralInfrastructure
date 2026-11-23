#!/usr/bin/env python3
"""Synthetic YOLO dataset from the aqaba_small Gazebo world.

Runs inside the px4-harmonic-sim image (gz python bindings, numpy, cv2):

  datagen.py world   --out /tmp/datagen.sdf [--no-shadows]
  datagen.py capture --out /data --scenes 1000 --shots 4 --seed 0 [--no-shadows]

`world` writes the aqaba_small district plus a pool of labelled assets and a
camera that matches drone vio_cam (640x640, 60 deg HFOV). `capture` shuffles
assets onto open ground, flies the camera through random poses and saves each
frame with the Gazebo bounding-box camera's visible 2D boxes as YOLO labels.
Use run_datagen.sh rather than calling this directly.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
import threading
import time
from pathlib import Path

WORLD = "yolo_datagen"
SCENE_JSON = Path("/catswarm/multidrone/harmonic/worlds/aqaba_small_scene.json")
BOX_TOPIC = "/datagen/boxes"
IMAGE_TOPIC = "/datagen/rgb"
IMG = 640
HFOV = 1.04719755

# YOLO class id, Gazebo label, model, pool size. The soldier and the
# "terrorist" (aqaba_fighter) share one class.
CLASSES = ["air_defense_radar", "air_defense_launcher", "human"]
POOLS = [
    (0, 10, "aqaba_s400", 2),
    (1, 11, "aqaba_s400_launcher", 2),
    (2, 12, "aqaba_soldier", 8),
    (2, 12, "aqaba_fighter", 8),
]
LABEL_TO_CLASS = {label: cls for cls, label, _, _ in POOLS}
PARK_Z = -200.0
MIN_BOX_PX = 3.0


def pool_names() -> list[tuple[int, str, str, int]]:
    out = []
    for cls, label, model, n in POOLS:
        out.extend((cls, model, f"dg_{model}_{i}", label) for i in range(n))
    return out


def build_world(shadows: bool) -> str:
    sh = "true" if shadows else "false"
    incs = []
    for i, (_cls, model, name, label) in enumerate(pool_names()):
        incs.append(
            f'<include><uri>model://{model}</uri><name>{name}</name>'
            f'<pose>{300.0 + i * 3.0} 300 {PARK_Z} 0 0 0</pose>'
            f'<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">'
            f'<label>{label}</label></plugin></include>'
        )
    return f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="{WORLD}">
  <physics name="default" type="ignored"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
  <scene><grid>false</grid><ambient>.36 .35 .33 1</ambient><background>.58 .72 .88 1</background><shadows>{sh}</shadows><sky/></scene>
  <light type="directional" name="sun"><cast_shadows>{sh}</cast_shadows><intensity>1.4</intensity><direction>-.55 .35 -.76</direction><diffuse>1 .93 .8 1</diffuse><specular>.4 .38 .34 1</specular></light>
  <light type="directional" name="sky_fill"><cast_shadows>false</cast_shadows><intensity>.35</intensity><direction>.5 -.3 -.81</direction><diffuse>.62 .72 .9 1</diffuse><specular>0 0 0 1</specular></light>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <include><uri>model://aqaba_small_district</uri><name>aqaba_small_district</name></include>
  {"".join(incs)}
  <model name="dg_cam"><static>true</static><pose>0 0 30 0 1.5707 0</pose>
    <link name="link">
    <!-- Labels only. Its own image topic has the boxes drawn into the pixels,
         so the training pictures come from the plain camera below (same as vio_cam). -->
    <sensor name="bbox" type="boundingbox_camera">
      <topic>{BOX_TOPIC}</topic><update_rate>20</update_rate><always_on>1</always_on>
      <camera><box_type>2d</box_type><horizontal_fov>{HFOV}</horizontal_fov>
        <image><width>{IMG}</width><height>{IMG}</height></image>
        <clip><near>0.1</near><far>600</far></clip></camera>
    </sensor>
    <sensor name="rgb" type="camera">
      <topic>{IMAGE_TOPIC}</topic><update_rate>20</update_rate><always_on>1</always_on>
      <camera><horizontal_fov>{HFOV}</horizontal_fov>
        <image><width>{IMG}</width><height>{IMG}</height><format>R8G8B8</format></image>
        <clip><near>0.1</near><far>600</far></clip></camera>
    </sensor></link></model>
</world></sdf>
"""


# ---------------------------------------------------------------- geometry

def point_in_poly(x: float, y: float, poly: list[list[float]]) -> bool:
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def dist_to_poly(x: float, y: float, poly: list[list[float]]) -> float:
    best = math.inf
    for i in range(len(poly)):
        ax, ay = poly[i - 1]
        bx, by = poly[i]
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length2))
        best = min(best, math.hypot(x - ax - t * dx, y - ay - t * dy))
    return best


class Ground:
    """Open ground of aqaba_small: inside the map bounds, clear of buildings."""

    def __init__(self, scene_path: Path):
        scene = json.loads(scene_path.read_text())
        self.xmin, self.ymin, self.xmax, self.ymax = scene["bounds_enu"]
        self.buildings = [c["polygon"] for c in scene["colliders"] if c["name"].startswith("building")]

    def free(self, x: float, y: float, clearance: float) -> bool:
        m = 3.0 + clearance
        if not (self.xmin + m < x < self.xmax - m and self.ymin + m < y < self.ymax - m):
            return False
        for poly in self.buildings:
            if point_in_poly(x, y, poly) or dist_to_poly(x, y, poly) < clearance:
                return False
        return True


def quat_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


# ---------------------------------------------------------------- scenes

# Clearance from buildings and spacing between objects, metres.
CLEAR = {0: 4.0, 1: 4.0, 2: 0.8}
SPACING = {0: 11.0, 1: 11.0, 2: 1.2}


def sample_scene(rng: random.Random, ground: Ground):
    """Cluster centre and (name, x, y, yaw) for every pool model used this scene."""
    cx = cy = 0.0
    for _ in range(500):
        cx = rng.uniform(ground.xmin, ground.xmax)
        cy = rng.uniform(ground.ymin, ground.ymax)
        if ground.free(cx, cy, 2.0):
            break
    if rng.random() < 0.1:
        return (cx, cy), []  # negative scene: background only

    by_class: dict[int, list[str]] = {}
    for cls, _model, name, _label in pool_names():
        by_class.setdefault(cls, []).append(name)
    want = {
        0: rng.choices([0, 1, 2], [0.35, 0.5, 0.15])[0],
        1: rng.choices([0, 1, 2], [0.35, 0.5, 0.15])[0],
        2: rng.choices([0, 1, 2, 4, 6, 10, 16], [0.15, 0.15, 0.15, 0.2, 0.15, 0.12, 0.08])[0],
    }
    placed: list[tuple[str, float, float, float, int]] = []
    for cls in (0, 1, 2):
        names = by_class[cls][:]
        rng.shuffle(names)
        radius = 25.0 if cls < 2 else rng.choice([4.0, 10.0, 22.0])
        for name in names[: want[cls]]:
            for _ in range(60):
                x = cx + rng.uniform(-radius, radius)
                y = cy + rng.uniform(-radius, radius)
                if not ground.free(x, y, CLEAR[cls]):
                    continue
                if any(math.hypot(x - px, y - py) < max(SPACING[cls], SPACING[pc]) for _n, px, py, _yw, pc in placed):
                    continue
                placed.append((name, x, y, rng.uniform(-math.pi, math.pi), cls))
                break
    return (cx, cy), [(n, x, y, yw) for n, x, y, yw, _c in placed]


def sample_camera(rng: random.Random, target: tuple[float, float], low_share: float = 0.2):
    """x, y, z, pitch, yaw for a camera looking near target from drone heights.

    `low_share` of the shots are 0.15-8 m up (pad, takeoff, landing). Without
    them, close-up blurry ground is unseen and reads as a frame-filling launcher.
    """
    tx = target[0] + rng.uniform(-12, 12)
    ty = target[1] + rng.uniform(-12, 12)
    alt = rng.uniform(0.15, 8.0) if rng.random() < low_share else rng.uniform(8.0, 45.0)
    down = math.radians(90.0 if rng.random() < 0.4 else rng.uniform(45.0, 90.0))
    yaw = rng.uniform(-math.pi, math.pi)
    back = alt / math.tan(down) if down < math.radians(89.5) else 0.0
    return tx - back * math.cos(yaw), ty - back * math.sin(yaw), alt, down, yaw


# ---------------------------------------------------------------- capture

def _pose_request(node, poses) -> bool:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V

    req = Pose_V()
    for name, x, y, z, roll, pitch, yaw in poses:
        p = req.pose.add()
        p.name = name
        p.position.x, p.position.y, p.position.z = x, y, z
        w, qx, qy, qz = quat_rpy(roll, pitch, yaw)
        p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = w, qx, qy, qz
    ok, rep = node.request(f"/world/{WORLD}/set_pose_vector", req, Pose_V, Boolean, 3000)
    return bool(ok and rep.data)


def _sun_request(node, sun: dict) -> bool:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.light_pb2 import Light

    light = Light()
    light.name = "sun"
    light.type = Light.DIRECTIONAL
    light.cast_shadows = sun["shadows"]
    light.intensity = sun["intensity"]
    light.direction.x, light.direction.y, light.direction.z = sun["direction"]
    light.diffuse.r, light.diffuse.g, light.diffuse.b = sun["diffuse"]
    light.diffuse.a = 1.0
    light.specular.r = light.specular.g = light.specular.b = 0.3
    light.specular.a = 1.0
    ok, rep = node.request(f"/world/{WORLD}/light_config", light, Light, Boolean, 2000)
    return bool(ok and rep.data)


def _service_worker(conn) -> None:
    """Service calls from a process with no subscriptions.

    A python Node that both subscribes and calls request() deadlocks: request()
    blocks holding the GIL while the transport thread that would deliver the
    reply waits for the GIL to run a subscription callback.
    """
    from gz.transport13 import Node

    node = Node()
    while True:
        item = conn.recv()
        if item is None:
            return
        kind, payload = item
        try:
            conn.send(_pose_request(node, payload) if kind == "poses" else _sun_request(node, payload))
        except Exception as exc:  # report, keep serving
            print(f"datagen: {kind} request error: {exc}", flush=True)
            conn.send(False)


class Capture:
    def __init__(self):
        import multiprocessing as mp

        ctx = mp.get_context("spawn")
        self._conn, child = ctx.Pipe()
        self._worker = ctx.Process(target=_service_worker, args=(child,), daemon=True)
        self._worker.start()

        from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
        from gz.msgs10.image_pb2 import Image
        from gz.transport13 import Node

        self.node = Node()
        self.lock = threading.Lock()
        self.images: dict[tuple[int, int], object] = {}
        self.boxes: dict[tuple[int, int], object] = {}
        self.box_count = 0
        self.node.subscribe(Image, IMAGE_TOPIC, self._on_image)
        self.node.subscribe(AnnotatedAxisAligned2DBox_V, BOX_TOPIC, self._on_boxes)

    @staticmethod
    def _key(msg) -> tuple[int, int]:
        return msg.header.stamp.sec, msg.header.stamp.nsec

    def _keep(self, store: dict, msg) -> None:
        store[self._key(msg)] = msg
        if len(store) > 30:
            store.pop(min(store))

    def _on_image(self, msg) -> None:
        with self.lock:
            self._keep(self.images, msg)

    def _on_boxes(self, msg) -> None:
        with self.lock:
            self._keep(self.boxes, msg)
            self.box_count += 1

    def _call(self, kind: str, payload) -> bool:
        self._conn.send((kind, payload))
        return bool(self._conn.recv())

    def set_poses(self, poses) -> bool:
        return self._call("poses", list(poses))

    def set_sun(self, rng: random.Random, shadows: bool) -> bool:
        elev = math.radians(rng.uniform(25, 80))
        az = rng.uniform(-math.pi, math.pi)
        warm = rng.uniform(0.8, 1.0)
        return self._call("sun", {
            "shadows": shadows,
            "intensity": rng.uniform(0.9, 1.6),
            "direction": (-math.cos(elev) * math.cos(az), -math.cos(elev) * math.sin(az), -math.sin(elev)),
            "diffuse": (1.0, 0.93 * warm + 0.07, 0.8 * warm + 0.2),
        })

    def fresh_frame(self, settle: int = 3, timeout: float = 10.0):
        """Image and boxes with the same stamp, rendered `settle` frames after now."""
        with self.lock:
            start = self.box_count
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.01)
            with self.lock:
                if self.box_count - start < settle:
                    continue
                for key in sorted(self.boxes, reverse=True):
                    if key in self.images:
                        return self.images[key], self.boxes[key]
        return None


def save_jpeg(msg, path: Path) -> None:
    import cv2
    import numpy as np

    if msg.width != IMG or msg.height != IMG:
        raise RuntimeError(f"unexpected image size {msg.width}x{msg.height}")
    rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise RuntimeError(f"cannot write {path}")


def yolo_lines(box_msg) -> list[str]:
    lines = []
    for ab in box_msg.annotated_box:
        cls = LABEL_TO_CLASS.get(int(ab.label))
        if cls is None:
            continue
        x1 = max(0.0, min(IMG, ab.box.min_corner.x))
        y1 = max(0.0, min(IMG, ab.box.min_corner.y))
        x2 = max(0.0, min(IMG, ab.box.max_corner.x))
        y2 = max(0.0, min(IMG, ab.box.max_corner.y))
        if x2 - x1 < MIN_BOX_PX or y2 - y1 < MIN_BOX_PX:
            continue
        lines.append(
            f"{cls} {(x1 + x2) / 2 / IMG:.6f} {(y1 + y2) / 2 / IMG:.6f} "
            f"{(x2 - x1) / IMG:.6f} {(y2 - y1) / IMG:.6f}"
        )
    return lines


def write_data_yaml(out: Path, root: str) -> None:
    names = "\n".join(f"  {i}: {n}" for i, n in enumerate(CLASSES))
    (out / "data.yaml").write_text(f"path: {root}\ntrain: images/train\nval: images/val\nnames:\n{names}\n")


def run_capture(args) -> int:
    rng = random.Random(args.seed)
    ground = Ground(SCENE_JSON)
    out = Path(args.out)
    for split in ("train", "val"):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)

    cap = Capture()
    if cap.fresh_frame(settle=1, timeout=180.0) is None:
        print("datagen: no frames from the bounding-box camera", file=sys.stderr)
        return 1

    park = {
        name: (name, 300.0 + 3.0 * i, 300.0, PARK_Z, 0.0, 0.0, 0.0)
        for i, (_c, _m, name, _l) in enumerate(pool_names())
    }
    counts = [0, 0, 0]
    saved = 0
    t0 = time.monotonic()
    for scene in range(args.scenes):
        # Split by scene so near-duplicate shots never straddle train/val.
        split = "val" if scene % 10 == 0 else "train"
        centre, objs = sample_scene(rng, ground)
        poses = dict(park)
        for name, x, y, yaw in objs:
            poses[name] = (name, x, y, 0.0, 0.0, 0.0, yaw)
        if not cap.set_poses(list(poses.values())):
            print(f"datagen: scene {scene} set_pose failed", flush=True)
            continue
        cap.set_sun(rng, not args.no_shadows)
        for shot in range(args.shots):
            # Aim at a placed object most of the time so the rarer vehicles get enough looks.
            target = centre
            if objs and rng.random() < 0.6:
                _n, ox, oy, _yw = rng.choice(objs)
                target = (ox, oy)
            x, y, z, down, yaw = sample_camera(rng, target, args.low_share)
            cap.set_poses([("dg_cam", x, y, z, 0.0, down, yaw)])
            frame = cap.fresh_frame()
            if frame is None:
                print(f"datagen: scene {scene} shot {shot} timed out", flush=True)
                continue
            img_msg, box_msg = frame
            lines = yolo_lines(box_msg)
            stem = f"{args.prefix}s{scene:05d}_{shot}"
            save_jpeg(img_msg, out / "images" / split / f"{stem}.jpg")
            (out / "labels" / split / f"{stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
            for ln in lines:
                counts[int(ln.split()[0])] += 1
            saved += 1
        if scene % 25 == 0:
            rate = saved / max(1e-6, time.monotonic() - t0)
            print(f"datagen: scene {scene}/{args.scenes} images={saved} "
                  f"boxes={dict(zip(CLASSES, counts))} {rate:.1f} img/s", flush=True)

    write_data_yaml(out, args.yaml_root or str(out))
    print(f"datagen: done images={saved} boxes={dict(zip(CLASSES, counts))}", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("world", help="write the datagen world SDF")
    w.add_argument("--out", required=True)
    w.add_argument("--no-shadows", action="store_true")
    c = sub.add_parser("capture", help="render and label images (world must be running)")
    c.add_argument("--out", required=True)
    c.add_argument("--scenes", type=int, default=1000)
    c.add_argument("--shots", type=int, default=4)
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("--no-shadows", action="store_true")
    c.add_argument("--low-share", type=float, default=0.2, help="share of shots 0.15-8 m above ground")
    c.add_argument("--prefix", default="", help="filename prefix, keeps runs apart in one dataset")
    c.add_argument("--yaml-root", default="", help="dataset path written to data.yaml (host path)")
    args = ap.parse_args()
    if args.cmd == "world":
        Path(args.out).write_text(build_world(not args.no_shadows))
        return 0
    return run_capture(args)


if __name__ == "__main__":
    raise SystemExit(main())
