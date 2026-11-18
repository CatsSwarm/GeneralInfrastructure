#!/usr/bin/env python3
"""Build the per-drone Gazebo Harmonic model SDF for CatSwarm (counterpart of
inject_iris_sensors.py + inject_iris_colors.py for Classic).

PX4's x500 models are made of <include merge='true'> chains that cannot be edited
after the fact, so this composes the same pieces into one model and then applies the
CatSwarm changes:

* rangefinder: the x500_flow lidar with Classic's 2 cm minimum / 35 m maximum
* optical flow: PX4's optical_flow + LW20 models, kept as includes
* VIO camera (optional): 640x640 @ 30 Hz, 60 deg, 10 cm forward, pitch from CATSWARM_VIO_PITCH
* body colour: the Observation Board palette for instance N (same table as Classic)

Usage (env: CATSWARM_VIO_CAM, CATSWARM_YOLO_DET, CATSWARM_VIO_PITCH as for Classic;
CATSWARM_GZ_SENSOR_HZ lowers lidar/flow render rate on weak GPUs, default 20):
    gen_model.py <instance_n> <out.sdf>      # models dir from $PX4_GZ_MODELS
"""
from __future__ import annotations

import copy
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from inject_iris_colors import rgba_for_instance  # noqa: E402
from inject_iris_sensors import (  # noqa: E402
    resolve_vio_pitch,
    vio_cam_enabled_for_instance,
    vio_cam_pose_xyzrpy,
)
from collision_feedback import add_contact_sensors  # noqa: E402

VIO_CAM_TOPIC = "catswarm/drone_{n}/vio_cam"
LIDAR_MIN_M = 0.02
LIDAR_MAX_M = 35.0
# Classic ran lidar and flow at 20 Hz. Every render sensor costs a full render pass, and
# PX4's 50 Hz default left a laptop GPU at ~10% real time with four drones.
SENSOR_HZ = 20
# PX4's own optical-flow sensor type; the unbound "gz:" prefix is not valid XML for ElementTree.
_GZ_ATTR, _GZ_ATTR_SAFE = "gz:type=", "gz_type_="
COLOURED_VISUALS = ("base_link_visual", "5010_motor_base_0", "5010_motor_base_1", "5010_motor_base_2", "5010_motor_base_3")

CAMERA_LINK = """
<link name='vio_cam_link'>
  <pose relative_to='base_link'>{pose}</pose>
  <gravity>false</gravity>
  <inertial><mass>0.01</mass>
    <inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-6</iyy><iyz>0</iyz><izz>1e-6</izz></inertia>
  </inertial>
  <sensor name='vio_cam' type='camera'>
    <topic>{topic}</topic>
    <update_rate>30</update_rate>
    <always_on>1</always_on>
    <camera>
      <horizontal_fov>1.04719755</horizontal_fov>
      <image><width>640</width><height>640</height><format>R8G8B8</format></image>
      <clip><near>0.05</near><far>300</far></clip>
    </camera>
  </sensor>
</link>
"""
CAMERA_JOINT = "<joint name='vio_cam_joint' type='fixed'><parent>base_link</parent><child>vio_cam_link</child></joint>"


def _load(models_dir: Path, name: str) -> ET.Element:
    text = (models_dir / name / "model.sdf").read_text(encoding="utf-8-sig").replace(_GZ_ATTR, _GZ_ATTR_SAFE)
    return ET.fromstring(text).find("model")


def _is_x500_include(el: ET.Element) -> bool:
    uri = el.findtext("uri", "")
    return el.tag == "include" and uri in ("x500", "model://x500", "model://x500_base")


def _paint(model: ET.Element, instance_n: int) -> None:
    r, g, b, a = rgba_for_instance(instance_n)
    colour = f"{r:.6f} {g:.6f} {b:.6f} {a:.6f}"
    for visual in model.iter("visual"):
        if visual.get("name") not in COLOURED_VISUALS:
            continue
        for old in visual.findall("material"):
            visual.remove(old)
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = colour
        ET.SubElement(material, "diffuse").text = colour
        ET.SubElement(material, "specular").text = "0.100000 0.100000 0.100000 1.000000"


def build_model_sdf(
    instance_n: int, models_dir: Path, *, camera: bool, pitch_deg: float, sensor_hz: int = SENSOR_HZ
) -> str:
    models_dir = Path(models_dir)
    model = ET.Element("model", name=f"x500_{instance_n}")
    for child in _load(models_dir, "x500_base"):
        model.append(copy.deepcopy(child))
    for child in _load(models_dir, "x500"):
        if not _is_x500_include(child):
            model.append(copy.deepcopy(child))
    for child in _load(models_dir, "x500_flow"):
        if _is_x500_include(child):
            continue
        if child.tag == "include" and child.findtext("uri") == "model://optical_flow":
            # Inlined so its cameras can run at SENSOR_HZ; kept at the include's mount pose.
            link = copy.deepcopy(_load(models_dir, "optical_flow").find("link[@name='flow_link']"))
            for old in link.findall("pose"):
                link.remove(old)
            link.insert(0, copy.deepcopy(child.find("pose")))
            model.append(link)
            continue
        model.append(copy.deepcopy(child))

    for name in ("lidar", "flow_camera", "optical_flow"):
        sensor = model.find(f".//sensor[@name='{name}']")
        for tag, value in (("update_rate", str(int(sensor_hz))), ("visualize", "false")):
            el = sensor.find(tag)
            if el is None:
                el = ET.SubElement(sensor, tag)
            el.text = value

    rng = model.find(".//sensor[@name='lidar']/ray/range")
    rng.find("min").text = str(LIDAR_MIN_M)
    rng.find("max").text = str(LIDAR_MAX_M)

    if camera:
        pose = vio_cam_pose_xyzrpy(pitch_deg)
        topic = VIO_CAM_TOPIC.format(n=instance_n)
        model.append(ET.fromstring(CAMERA_LINK.format(pose=pose, topic=topic)))
        model.append(ET.fromstring(CAMERA_JOINT))

    add_contact_sensors(model)
    _paint(model, instance_n)

    sdf = ET.Element("sdf", version="1.9")
    sdf.append(model)
    ET.indent(sdf)
    return ET.tostring(sdf, encoding="unicode").replace(_GZ_ATTR_SAFE, _GZ_ATTR)


def main() -> None:
    if len(sys.argv) != 3:
        raise SystemExit(f"usage: {sys.argv[0]} <instance_n> <out.sdf>")
    n = int(sys.argv[1])
    models = os.environ.get("PX4_GZ_MODELS")
    if not models:
        raise SystemExit("gen_model: PX4_GZ_MODELS is not set (source gz_env.sh first)")
    cam = vio_cam_enabled_for_instance(n)
    hz = int(os.environ.get("CATSWARM_GZ_SENSOR_HZ", SENSOR_HZ))
    if hz < 1:
        raise SystemExit(f"gen_model: CATSWARM_GZ_SENSOR_HZ must be >= 1, got {hz}")
    Path(sys.argv[2]).write_text(
        build_model_sdf(n, Path(models), camera=cam, pitch_deg=resolve_vio_pitch(), sensor_hz=hz)
    )
    print(f"gen_model: x500_{n} camera={'on' if cam else 'off'} -> {sys.argv[2]}")


if __name__ == "__main__":
    main()
