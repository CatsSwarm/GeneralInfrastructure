#!/usr/bin/env python3
"""Extend the VisDrone YOLO with the aqaba_small air defenses (S-400 radar and launcher).

Blender loads the exact Gazebo models of ``harmonic/worlds/aqaba_small.sdf`` (district,
radar, launcher, fighters, soldiers) and renders them from the drone camera (640x640,
60 degree field of view, pitch from straight down to 35 degrees below the horizon), with
the vehicles and people moved around the lot. Labels come from projecting each model's
vertices; buildings that hide most of a model drop its label. Fighters and soldiers are
labelled ``pedestrian``.

The new model keeps the 11 VisDrone classes (their weights are copied over) and adds
``air_defense_radar`` and ``air_defense_launcher``. It trains on the renders plus a
VisDrone subset so cars and people are not forgotten.

    python3 train_gazebo_airdefense.py            # render, prepare, train, evaluate
    python3 train_gazebo_airdefense.py --skip-render
"""
from __future__ import annotations

import argparse
import math
import os
import random
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORLDS = ROOT / "harmonic" / "worlds"
WORLD_SDF = WORLDS / "aqaba_small.sdf"
DATA = Path(os.environ.get("CATSWARM_AIRDEF_DATA", Path.home() / "datasets" / "catswarm_airdefense"))
RENDERS = DATA / "renders"
VISDRONE = Path(os.environ.get("CATSWARM_VISDRONE", Path.home() / "datasets" / "VisDrone"))
BASE_WEIGHTS = ROOT / "weights" / "visdrone_yolo11s.pt"
WEIGHTS = ROOT / "weights" / "visdrone_airdefense_yolo11s.pt"
VISDRONE_NAMES = ["pedestrian", "people", "bicycle", "car", "van", "truck", "tricycle",
                  "awning-tricycle", "bus", "motor", "others"]
NAMES = VISDRONE_NAMES + ["air_defense_radar", "air_defense_launcher"]
LABELS = {"aqaba_s400": 11, "aqaba_s400_launcher": 12, "aqaba_soldier": 0, "aqaba_fighter": 0}
SIZE = 640
HFOV = math.radians(60.0)
RENDER_COUNT = int(os.environ.get("CATSWARM_AIRDEF_RENDERS", "1500"))
VISDRONE_TRAIN = 2500


def find_blender() -> str:
    for candidate in (os.environ.get("BLENDER"), shutil.which("blender"),
                      *sorted(map(str, Path.home().glob(".cache/blender-*/blender")), reverse=True),
                      str(Path.home() / ".local/bin/blender")):
        if candidate and Path(candidate).is_file():
            return candidate
    raise SystemExit("train_gazebo_airdefense: Blender not found (set BLENDER=/path/to/blender)")


def world_includes() -> list[tuple[str, str, list[float]]]:
    """(model, instance name, x y z roll pitch yaw) for every include in aqaba_small.sdf."""
    out = []
    for block in re.findall(r"<include>(.*?)</include>", WORLD_SDF.read_text(), re.S):
        model = re.search(r"model://([^<]+)", block).group(1)
        name = re.search(r"<name>([^<]+)", block).group(1)
        pose = re.search(r"<pose>([^<]+)", block)
        out.append((model, name, [float(v) for v in pose.group(1).split()] if pose else [0.0] * 6))
    return out


# --------------------------------------------------------------------------- Blender side
def render_dataset() -> None:
    import bpy
    import numpy as np
    from mathutils import Euler, Matrix, Vector
    from mathutils.bvhtree import BVHTree

    rng = random.Random(23)
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            folder = RENDERS / kind / split
            if folder.exists():
                shutil.rmtree(folder)
            folder.mkdir(parents=True)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE_NEXT"
    scene.eevee.taa_render_samples = 16
    scene.render.resolution_x = scene.render.resolution_y = SIZE
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 85
    scene.view_settings.view_transform = "Standard"
    world = bpy.data.worlds.new("sky")
    scene.world = world
    world.use_nodes = True
    sky = world.node_tree.nodes["Background"]
    sky.inputs[0].default_value = (0.55, 0.68, 0.85, 1.0)

    images: dict[str, object] = {}

    def image(uri: str, data: bool):
        path = WORLDS / "models" / uri.removeprefix("model://")
        if str(path) not in images:
            img = bpy.data.images.load(str(path), check_existing=True)
            if data:
                img.colorspace_settings.name = "Non-Color"
            images[str(path)] = img
        return images[str(path)]

    def material(key: str, xml) -> object:
        """Gazebo PBR: base colour = diffuse x albedo map; normal and roughness maps."""
        if key in bpy.data.materials:
            return bpy.data.materials[key]
        mat = bpy.data.materials.new(key)
        mat.use_nodes = True
        nodes, links = mat.node_tree.nodes, mat.node_tree.links
        bsdf = nodes["Principled BSDF"]
        diffuse = [float(v) for v in (xml.findtext("diffuse") or "1 1 1 1").split()]
        metal = xml.find("pbr/metal")
        bsdf.inputs["Roughness"].default_value = float(metal.findtext("roughness", "0.78")) if metal is not None else 0.78
        bsdf.inputs["Metallic"].default_value = float(metal.findtext("metalness", "0")) if metal is not None else 0.0
        albedo = metal.findtext("albedo_map") if metal is not None else None
        if albedo:
            tex = nodes.new("ShaderNodeTexImage")
            tex.image = image(albedo, False)
            if any(abs(c - 1.0) > 1e-3 for c in diffuse[:3]):
                mix = nodes.new("ShaderNodeMix")
                mix.data_type, mix.blend_type = "RGBA", "MULTIPLY"
                mix.inputs["Factor"].default_value = 1.0
                mix.inputs[7].default_value = (*diffuse[:3], 1.0)
                links.new(tex.outputs["Color"], mix.inputs[6])
                links.new(mix.outputs[2], bsdf.inputs["Base Color"])
            else:
                links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
        else:
            bsdf.inputs["Base Color"].default_value = (*diffuse[:3], 1.0)
        normal = metal.findtext("normal_map") if metal is not None else None
        if normal:
            tex = nodes.new("ShaderNodeTexImage")
            tex.image = image(normal, True)
            nmap = nodes.new("ShaderNodeNormalMap")
            links.new(tex.outputs["Color"], nmap.inputs["Color"])
            links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
        return mat

    def load_model(model: str):
        """Import every visual of a Gazebo model and join them into one object at the origin."""
        sdf = ET.parse(WORLDS / "models" / model / "model.sdf")
        parts = []
        for visual in sdf.iter("visual"):
            uri = visual.findtext("geometry/mesh/uri")
            before = set(bpy.data.objects)
            bpy.ops.wm.collada_import(filepath=str(WORLDS / "models" / uri.removeprefix("model://")))
            new = [o for o in bpy.data.objects if o not in before]
            mat = material(f"{model}/{visual.get('name')}", visual.find("material"))
            for obj in new:
                if obj.type != "MESH":
                    bpy.data.objects.remove(obj, do_unlink=True)
                    continue
                obj.data.materials.clear()
                obj.data.materials.append(mat)
                parts.append(obj)
        bpy.ops.object.select_all(action="DESELECT")
        for obj in parts:
            obj.select_set(True)
        bpy.context.view_layer.objects.active = parts[0]
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        if len(parts) > 1:
            bpy.ops.object.join()
        obj = bpy.context.view_layer.objects.active
        obj.name = model
        return obj

    def place(obj, x: float, y: float, yaw: float) -> None:
        obj.location = (x, y, 0.0)
        obj.rotation_euler = (0.0, 0.0, yaw)

    includes = world_includes()
    district = load_model("aqaba_small_district")
    depsgraph = bpy.context.evaluated_depsgraph_get()
    occluders = BVHTree.FromObject(district, depsgraph)
    colliders = [c for c in __import__("json").loads((WORLDS / "aqaba_small_scene.json").read_text())["colliders"]
                 if c["name"] != "ground" and c.get("z_max", 0) > 1.0 and "polygon" in c]
    bounds = __import__("json").loads((WORLDS / "aqaba_small_scene.json").read_text())["bounds_enu"]

    def inside_building(x: float, y: float) -> bool:
        for c in colliders:
            poly, hit = c["polygon"], False
            for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
                if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                    hit = not hit
            if hit:
                return True
        return False

    templates, actors = {}, []
    for model, name, pose in includes:
        if model not in LABELS:
            continue
        if model not in templates:
            templates[model] = load_model(model)
            obj = templates[model]
        else:
            obj = templates[model].copy()
            bpy.context.collection.objects.link(obj)
        verts = np.empty(len(obj.data.vertices) * 3, dtype=np.float64)
        obj.data.vertices.foreach_get("co", verts)
        verts = verts.reshape(-1, 3)
        sample = verts[np.random.default_rng(len(actors)).choice(len(verts), min(150, len(verts)), replace=False)]
        actors.append({"obj": obj, "model": model, "home": (pose[0], pose[1], pose[5]), "verts": verts,
                       "sample": sample, "extent": float(np.abs(verts[:, :2]).max())})
        place(obj, pose[0], pose[1], pose[5])
    defenses = [a for a in actors if a["model"] in ("aqaba_s400", "aqaba_s400_launcher")]
    people = [a for a in actors if a not in defenses]
    print(f"train_gazebo_airdefense: {len(defenses)} air defenses, {len(people)} people", flush=True)

    def footprint_free(x: float, y: float, yaw: float, half_len: float, half_w: float) -> bool:
        if not (bounds[0] + half_len < x < bounds[2] - half_len and bounds[1] + half_len < y < bounds[3] - half_len):
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        for dx in (-half_len, 0.0, half_len):
            for dy in (-half_w, 0.0, half_w):
                if inside_building(x + c * dx - s * dy, y + s * dx + c * dy):
                    return False
        return True

    def shuffle_scene() -> None:
        taken = []
        for actor in defenses:
            hx, hy, hyaw = actor["home"]
            x, y, yaw = hx, hy, hyaw
            if rng.random() > 0.35:
                for _ in range(40):
                    cx, cy, cyaw = hx + rng.uniform(-22, 22), hy + rng.uniform(-22, 22), rng.uniform(-math.pi, math.pi)
                    if footprint_free(cx, cy, cyaw, 6.5, 2.0) and all(math.hypot(cx - tx, cy - ty) > 10 for tx, ty in taken):
                        x, y, yaw = cx, cy, cyaw
                        break
            taken.append((x, y))
            place(actor["obj"], x, y, yaw)
        for actor in people:
            hx, hy, hyaw = actor["home"]
            x, y, yaw = hx, hy, hyaw
            if rng.random() > 0.4:
                ax, ay = rng.choice(taken) if rng.random() < 0.7 else (hx, hy)
                for _ in range(30):
                    r, a = rng.uniform(5, 18), rng.uniform(-math.pi, math.pi)
                    cx, cy = ax + r * math.cos(a), ay + r * math.sin(a)
                    if footprint_free(cx, cy, 0, .4, .4) and all(math.hypot(cx - tx, cy - ty) > 6 for tx, ty in taken):
                        x, y, yaw = cx, cy, rng.uniform(-math.pi, math.pi)
                        break
            place(actor["obj"], x, y, yaw)

    bpy.ops.object.light_add(type="SUN")
    sun = bpy.context.object
    sun.data.use_shadow = True
    sun.data.angle = math.radians(1.0)
    bpy.ops.object.light_add(type="SUN")
    fill = bpy.context.object
    fill.data.use_shadow = False
    fill.data.color = (0.62, 0.72, 0.9)

    def shuffle_light() -> None:
        elev, azim = math.radians(rng.uniform(30, 85)), rng.uniform(-math.pi, math.pi)
        sun.rotation_euler = Euler((math.pi / 2 - elev, 0.0, azim + math.pi / 2), "XYZ")
        sun.data.energy = rng.uniform(3.0, 5.5)
        sun.data.color = (1.0, rng.uniform(0.88, 0.97), rng.uniform(0.72, 0.88))
        fill.rotation_euler = Euler((math.radians(rng.uniform(20, 50)), 0.0, azim + math.pi * 1.5), "XYZ")
        fill.data.energy = rng.uniform(0.4, 1.2)
        sky.inputs[1].default_value = rng.uniform(0.35, 0.8)

    bpy.ops.object.camera_add()
    cam = bpy.context.object
    cam.data.sensor_fit = "HORIZONTAL"
    cam.data.angle = HFOV
    cam.data.clip_end = 1000.0
    scene.camera = cam
    tan_half = math.tan(HFOV / 2)

    def shuffle_camera() -> None:
        if rng.random() < 0.85:
            tx, ty = defenses[rng.randrange(len(defenses))]["obj"].location.xy
        else:
            tx, ty = rng.uniform(bounds[0], bounds[2]), rng.uniform(bounds[1], bounds[3])
        alt = rng.uniform(10, 60)
        depression = math.radians(90.0 - abs(rng.gauss(0, 2)) if rng.random() < 0.5 else rng.uniform(35, 88))
        yaw = rng.uniform(-math.pi, math.pi)
        rot = Euler((math.pi / 2 - depression, 0.0, yaw), "XYZ")
        forward = rot.to_matrix() @ Vector((0.0, 0.0, -1.0))
        reach = alt / math.sin(depression)
        spread = 0.8 * reach * tan_half
        aim = Vector((tx + rng.uniform(-spread, spread), ty + rng.uniform(-spread, spread), 0.0))
        cam.location = aim - forward * reach
        cam.location.z = max(cam.location.z, 4.0)
        cam.rotation_euler = rot

    def label(actor) -> str | None:
        """YOLO line from all vertices in front of the camera; None if mostly hidden or tiny."""
        to_cam = np.array(cam.matrix_world.inverted()) @ np.array(actor["obj"].matrix_world)
        pts = actor["verts"] @ to_cam[:3, :3].T + to_cam[:3, 3]
        front = pts[:, 2] < -0.1
        if not front.any():
            return None
        u = 0.5 + pts[front, 0] / (-pts[front, 2]) / (2 * tan_half)
        v = 0.5 - pts[front, 1] / (-pts[front, 2]) / (2 * tan_half)
        inframe = (u > 0) & (u < 1) & (v > 0) & (v < 1)
        if inframe.sum() < 3 or front.sum() < 0.9 * len(pts):
            return None
        world = np.array(actor["obj"].matrix_world)
        origin = cam.matrix_world.translation
        visible = total = 0
        for co in actor["sample"] @ world[:3, :3].T + world[:3, 3]:
            target = Vector(co)
            local = cam.matrix_world.inverted() @ target
            if local.z >= -0.1:
                continue
            su, sv = 0.5 + local.x / -local.z / (2 * tan_half), 0.5 - local.y / -local.z / (2 * tan_half)
            if not (0 < su < 1 and 0 < sv < 1):
                continue
            total += 1
            ray = target - origin
            hit = occluders.ray_cast(origin, ray.normalized(), max(ray.length - 0.3, 0.0))
            visible += hit[0] is None
        if total == 0 or visible / total < 0.25:
            return None
        x1, x2 = max(0.0, float(u.min())), min(1.0, float(u.max()))
        y1, y2 = max(0.0, float(v.min())), min(1.0, float(v.max()))
        minimum = 4 / SIZE if LABELS[actor["model"]] == 0 else 8 / SIZE
        if x2 - x1 < minimum or y2 - y1 < minimum:
            return None
        return f"{LABELS[actor['model']]} {(x1 + x2) / 2:.6f} {(y1 + y2) / 2:.6f} {x2 - x1:.6f} {y2 - y1:.6f}"

    counts = [0] * len(NAMES)
    for index in range(RENDER_COUNT):
        shuffle_scene()
        shuffle_light()
        shuffle_camera()
        bpy.context.view_layer.update()
        lines = [line for line in (label(a) for a in actors) if line]
        for line in lines:
            counts[int(line.split()[0])] += 1
        split = "val" if index % 5 == 0 else "train"
        stem = f"aqaba_{index:05d}"
        scene.render.filepath = str(RENDERS / "images" / split / f"{stem}.jpg")
        bpy.ops.render.render(write_still=True)
        (RENDERS / "labels" / split / f"{stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
        if index % 50 == 0:
            print(f"train_gazebo_airdefense: render {index}/{RENDER_COUNT}", flush=True)
    print("train_gazebo_airdefense: rendered labels " +
          ", ".join(f"{NAMES[i]}={n}" for i, n in enumerate(counts) if n), flush=True)


# --------------------------------------------------------------------------- host side
def visdrone_to_yolo(split: str, limit: int | None, seed: int = 5) -> list[Path]:
    """VisDrone2019-DET annotations -> YOLO labels (category c -> class c-1, ignored regions dropped)."""
    from PIL import Image

    src = VISDRONE / f"VisDrone2019-DET-{split}"
    if not (src / "annotations").is_dir():
        raise SystemExit(f"train_gazebo_airdefense: missing {src}/annotations (download VisDrone2019-DET-{split}.zip "
                         f"from https://github.com/ultralytics/assets/releases/download/v0.0.0/ into {VISDRONE})")
    stems = sorted(p.stem for p in (src / "annotations").glob("*.txt"))
    if limit:
        stems = random.Random(seed).sample(stems, min(limit, len(stems)))
    out_labels = DATA / "visdrone" / "labels" / split
    out_images = DATA / "visdrone" / "images" / split
    out_labels.mkdir(parents=True, exist_ok=True)
    out_images.mkdir(parents=True, exist_ok=True)
    images = []
    for stem in stems:
        image = src / "images" / f"{stem}.jpg"
        width, height = Image.open(image).size
        lines = []
        for row in (src / "annotations" / f"{stem}.txt").read_text().splitlines():
            fields = row.strip().rstrip(",").split(",")
            if len(fields) < 6 or fields[4] == "0":
                continue
            x, y, w, h, category = (int(fields[i]) for i in (0, 1, 2, 3, 5))
            if not 1 <= category <= 11 or w <= 0 or h <= 0:
                continue
            lines.append(f"{category - 1} {(x + w / 2) / width:.6f} {(y + h / 2) / height:.6f} {w / width:.6f} {h / height:.6f}")
        (out_labels / f"{stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
        link = out_images / f"{stem}.jpg"
        if not link.exists():
            link.symlink_to(image)
        images.append(link)
    return images


def write_data_yaml() -> tuple[Path, Path]:
    lists = {}
    for split, limit in (("train", VISDRONE_TRAIN), ("val", None)):
        visdrone = visdrone_to_yolo(split, limit)
        renders = sorted((RENDERS / "images" / split).glob("*.jpg"))
        if not renders:
            raise SystemExit(f"train_gazebo_airdefense: no renders in {RENDERS / 'images' / split}")
        lists[split] = (renders, visdrone)
        (DATA / f"{split}.txt").write_text("\n".join(map(str, renders + visdrone)) + "\n")
        (DATA / f"{split}_renders.txt").write_text("\n".join(map(str, renders)) + "\n")
        (DATA / f"{split}_visdrone.txt").write_text("\n".join(map(str, visdrone)) + "\n")
        print(f"train_gazebo_airdefense: {split}: {len(renders)} renders + {len(visdrone)} VisDrone", flush=True)
    names = "".join(f"  {i}: {n}\n" for i, n in enumerate(NAMES))
    yaml = DATA / "data.yaml"
    yaml.write_text(f"path: {DATA}\ntrain: train.txt\nval: val.txt\nnames:\n{names}")
    for part in ("renders", "visdrone"):
        (DATA / f"data_{part}.yaml").write_text(f"path: {DATA}\ntrain: train.txt\nval: val_{part}.txt\nnames:\n{names}")
    return yaml, DATA


def init_checkpoint() -> Path:
    """VisDrone YOLO11s with a 13-class head; the 11 existing class rows are copied, not relearned."""
    import torch
    from ultralytics.nn.tasks import DetectionModel

    old = torch.load(BASE_WEIGHTS, map_location="cpu", weights_only=False)["model"].float()
    new = DetectionModel(dict(old.yaml), nc=len(NAMES), verbose=False)
    state, target = old.state_dict(), new.state_dict()
    copied = partial = 0
    for key, value in target.items():
        if key not in state:
            continue
        if state[key].shape == value.shape:
            target[key] = state[key]
            copied += 1
        elif value.shape[0] == len(NAMES) and state[key].shape[0] == len(VISDRONE_NAMES) and value.shape[1:] == state[key].shape[1:]:
            target[key][: len(VISDRONE_NAMES)] = state[key]
            partial += 1
    new.load_state_dict(target)
    new.names = dict(enumerate(NAMES))
    print(f"train_gazebo_airdefense: init from {BASE_WEIGHTS.name}: {copied} tensors copied, {partial} class heads extended", flush=True)
    path = DATA / "init_13class.pt"
    torch.save({"model": new.half(), "train_args": {}, "epoch": -1}, path)
    return path


def train(epochs: int, batch: int) -> Path:
    from ultralytics import YOLO

    yaml, _ = write_data_yaml()
    model = YOLO(str(init_checkpoint()))
    model.train(data=str(yaml), epochs=epochs, imgsz=SIZE, batch=batch, device=0, workers=4,
                project=str(DATA / "runs"), name="airdefense", exist_ok=True, pretrained=True,
                optimizer="AdamW", lr0=0.001, warmup_epochs=1, close_mosaic=5, patience=15, cache=False)
    best = DATA / "runs" / "airdefense" / "weights" / "best.pt"
    shutil.copy2(best, WEIGHTS)
    print(f"train_gazebo_airdefense: wrote {WEIGHTS}", flush=True)
    return WEIGHTS


def evaluate() -> None:
    from ultralytics import YOLO

    for part in ("renders", "visdrone"):
        for weights in (BASE_WEIGHTS, WEIGHTS):
            if part == "renders" and weights == BASE_WEIGHTS:
                continue
            metrics = YOLO(str(weights)).val(data=str(DATA / f"data_{part}.yaml"), imgsz=SIZE, batch=8, device=0,
                                             plots=False, verbose=False, project=str(DATA / "runs"), name="eval", exist_ok=True)
            per_class = {NAMES[c]: round(float(metrics.box.maps[i] if hasattr(metrics.box, "maps") else 0), 3)
                         for i, c in enumerate(metrics.box.ap_class_index)}
            print(f"train_gazebo_airdefense: eval {part:8s} {weights.name}: mAP50={metrics.box.map50:.3f} "
                  f"mAP50-95={metrics.box.map:.3f}", flush=True)
            if part == "renders":
                for c in (0, 11, 12):
                    if c in list(metrics.box.ap_class_index):
                        i = list(metrics.box.ap_class_index).index(c)
                        p, r, ap50, ap = metrics.box.class_result(i)
                        print(f"    {NAMES[c]:22s} P={p:.3f} R={r:.3f} AP50={ap50:.3f} AP50-95={ap:.3f}", flush=True)
            del per_class


def main() -> None:
    if "bpy" in sys.modules:
        render_dataset()
        return
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--skip-render", action="store_true", help="Reuse the existing renders")
    parser.add_argument("--render-only", action="store_true")
    parser.add_argument("--eval-only", action="store_true")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=16)
    args = parser.parse_args()
    if args.eval_only:
        write_data_yaml()
        evaluate()
        return
    if not args.skip_render:
        subprocess.run([find_blender(), "-b", "--factory-startup", "--python", str(Path(__file__).resolve())], check=True)
    if args.render_only:
        return
    train(args.epochs, args.batch)
    evaluate()


if __name__ == "__main__":
    main()
