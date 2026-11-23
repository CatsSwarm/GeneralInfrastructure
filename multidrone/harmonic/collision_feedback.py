#!/usr/bin/env python3
"""Optional visual collision feedback for the Harmonic simulator."""
from __future__ import annotations

import argparse
import math
import multiprocessing
import queue
import random
import struct
import threading
import time
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

CONTACT_TOPIC = "/catswarm/collision_contacts"
CONTROL_FILE = Path("/tmp/catswarm_collision_feedback.enabled")
EFFECT_DIR = Path("/tmp/catswarm_collision_fx")
GROUND_NAMES = {"ground", "ground_plane", "floor", "terrain", "heightmap"}
EFFECT_PREFIX = "catswarm_"
EXPLOSION_SECONDS = 11
DEBRIS_SECONDS = 14
DEFAULT_STEP_SIZE = 0.004
MIN_DEBRIS_MASS = 0.03
MIN_DEBRIS_INERTIA = 2e-5

# Colour over particle lifetime: (fraction, r, g, b, a).
GRADIENTS = {
    "fire": ((0, 1, .97, .8, 1), (.08, 1, .85, .4, 1), (.25, 1, .55, .12, .95), (.45, .85, .28, .05, .85),
             (.65, .35, .12, .05, .6), (.85, .12, .1, .09, .35), (1, .08, .08, .08, 0)),
    "smoke": ((0, .06, .06, .06, 0), (.12, .06, .06, .06, 0), (.22, .08, .075, .07, .9), (.55, .2, .19, .18, .7),
              (1, .38, .37, .36, 0)),
    "blast": ((0, .9, .86, .78, .4), (.3, .78, .73, .65, .25), (1, .7, .66, .6, 0)),
    "spark": ((0, 1, 1, .9, 1), (.4, 1, .75, .25, 1), (1, .9, .25, .05, 0)),
    "trail": ((0, 1, .6, .15, .9), (.15, .25, .12, .06, .7), (1, .32, .32, .32, 0)),
}

def add_contact_sensors(model: ET.Element) -> None:
    for link in model.findall("link"):
        collisions = link.findall("collision")
        if not collisions:
            continue
        sensor = ET.SubElement(link, "sensor", name="catswarm_contact", type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "30"
        contact = ET.SubElement(sensor, "contact")
        ET.SubElement(contact, "topic").text = CONTACT_TOPIC
        for collision in collisions:
            ET.SubElement(contact, "collision").text = collision.get("name")


def prepare_world_sdf(text: str) -> str:
    root = ET.fromstring(text)
    world = root.find("world")
    if world is None:
        raise ValueError("collision feedback requires an SDF world")
    if not world.findall("plugin"):
        for filename, name in (
            ("physics", "Physics"),
            ("user-commands", "UserCommands"),
            ("scene-broadcaster", "SceneBroadcaster"),
            ("sensors", "Sensors"),
            ("imu", "Imu"),
            ("air-pressure", "AirPressure"),
            ("magnetometer", "Magnetometer"),
            ("navsat", "NavSat"),
        ):
            plugin = ET.SubElement(world, "plugin", filename=f"gz-sim-{filename}-system", name=f"gz::sim::systems::{name}")
            if name == "Sensors":
                ET.SubElement(plugin, "render_engine").text = "ogre2"
    for filename, name in (
        ("gz-sim-contact-system", "gz::sim::systems::Contact"),
        ("gz-sim-particle-emitter-system", "gz::sim::systems::ParticleEmitter"),
        ("gz-sim-apply-link-wrench-system", "gz::sim::systems::ApplyLinkWrench"),
    ):
        if not any(plugin.get("name") == name for plugin in world.findall("plugin")):
            ET.SubElement(world, "plugin", filename=filename, name=name)
    return ET.tostring(root, encoding="unicode")


def _write_png(path: Path, width: int, height: int, pixel) -> None:
    rows = bytearray()
    for y in range(height):
        rows.append(0)
        for x in range(width):
            rows.extend(max(0, min(255, round(255 * value))) for value in pixel(x, y))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
                     + chunk(b"IDAT", zlib.compress(bytes(rows))) + chunk(b"IEND", b""))


def _noise(u: float, v: float, seed: int) -> float:
    """Smooth fractal value noise in [0, 1] (no stripes or rings on the sprites)."""
    def corner(i, j, octave):
        return math.sin(i * 127.1 + j * 311.7 + seed * 74.7 + octave * 19.3) * 43758.5453 % 1

    total, amplitude, frequency = 0.0, .5, 3
    for octave in range(4):
        x, y = u * frequency, v * frequency
        i, j = math.floor(x), math.floor(y)
        fx, fy = x - i, y - j
        sx, sy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
        a, b, c, d = (corner(i + di, j + dj, octave) for di, dj in ((0, 0), (1, 0), (0, 1), (1, 1)))
        total += amplitude * (a + (b - a) * sx + (c - a) * sy + (a - b - c + d) * sx * sy)
        amplitude, frequency = amplitude / 2, frequency * 2
    return total / .9375


def _sprite(kind: str, size: int = 64):
    lobes = ((-.3, -.2, .55), (.3, -.25, .5), (0, .3, .55), (-.25, .25, .4), (.3, .25, .4), (0, 0, .7))

    def pixel(x, y):
        u, v = (x + .5) / size * 2 - 1, (y + .5) / size * 2 - 1
        edge = max(0.0, 1 - math.hypot(u, v))
        if kind == "spark":
            return 1, 1, 1, edge ** 3
        if kind == "fire":
            return 1, 1, 1, min(1.0, 1.4 * edge ** 1.1 * (.45 + .7 * _noise(u, v, 1)))
        density = sum(max(0.0, 1 - math.hypot(u - cx, v - cy) / r) ** 2 for cx, cy, r in lobes)
        return 1, 1, 1, min(1.0, min(1.0, density) * (.5 + .7 * _noise(u, v, 2)) * edge ** .6)
    return pixel


def _gradient(keys, width: int = 64):
    def pixel(x, _y):
        t = x / (width - 1)
        for start, end in zip(keys, keys[1:]):
            if start[0] <= t <= end[0]:
                mix = (t - start[0]) / (end[0] - start[0])
                return tuple(a + (b - a) * mix for a, b in zip(start[1:], end[1:]))
        return keys[-1][1:]
    return pixel


def write_effect_textures(directory: Path = EFFECT_DIR) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    for kind in ("smoke", "fire", "spark"):
        _write_png(directory / f"{kind}.png", 64, 64, _sprite(kind))
    for name, keys in GRADIENTS.items():
        _write_png(directory / f"{name}_gradient.png", 64, 1, _gradient(keys))


def _emitter(name: str, *, texture: str, gradient: str, duration: float, lifetime: float, rate: float,
             size: float, velocity: tuple[float, float], scale_rate: float = 0, yaw: float = 0,
             elevation: float = 0, volume: float = 0, spread: float = 0, directory: Path = EFFECT_DIR) -> str:
    # Ogre emits strictly along the emitter's +X; `spread` is a sideways box so rings close up.
    kind, extent = ("box", f".05 {spread} .15") if spread else ("ellipsoid" if volume else "point", f"{volume} {volume} {volume}")
    return f"""<particle_emitter name='{name}' type='{kind}'>
          <pose>0 0 0 0 {-elevation:.4f} {yaw:.4f}</pose>
          <emitting>true</emitting><duration>{duration}</duration>
          <size>{extent}</size><particle_size>{size} {size} {size}</particle_size>
          <lifetime>{lifetime}</lifetime><rate>{rate}</rate><scale_rate>{scale_rate}</scale_rate>
          <min_velocity>{velocity[0]}</min_velocity><max_velocity>{velocity[1]}</max_velocity>
          <color_range_image>{directory / f"{gradient}_gradient.png"}</color_range_image>
          <particle_scatter_ratio>0</particle_scatter_ratio>
          <material><diffuse>1 1 1 1</diffuse>
            <pbr><metal><albedo_map>{directory / f"{texture}.png"}</albedo_map></metal></pbr>
          </material>
        </particle_emitter>"""


def _ring(prefix: str, count: int, elevation: float, phase: float = 0, **kwargs) -> list[str]:
    return [_emitter(f"{prefix}_{index}", yaw=phase + 2 * math.pi * index / count, elevation=elevation, **kwargs)
            for index in range(count)]


def explosion_sdf(name: str) -> str:
    up = math.pi / 2
    fire = dict(texture="fire", gradient="fire")
    smoke = dict(texture="smoke", gradient="smoke")
    blast = dict(texture="smoke", gradient="blast", duration=.06, lifetime=.35, scale_rate=1.5)
    jets = dict(**fire, duration=.2, lifetime=.6, rate=220, size=.45, velocity=(2, 5), scale_rate=1.8)
    spark = dict(texture="spark", gradient="spark", duration=.15, lifetime=.8, rate=60, size=.1, velocity=(7, 15))
    emitters = [
        _emitter("flash", **fire, duration=.08, lifetime=.22, rate=300, size=1.4, velocity=(.2, .6),
                 scale_rate=5, elevation=up, volume=.8),
        _emitter("fireball", **fire, duration=.45, lifetime=1.1, rate=500, size=.7, velocity=(.5, 2.5),
                 scale_rate=1.4, elevation=up, volume=1.2),
        *_ring("flame_low", 3, math.radians(20), **jets),
        *_ring("flame_high", 3, math.radians(55), math.pi / 3, **jets),
        *_ring("spark_low", 3, math.radians(25), .4, **spark),
        *_ring("spark_high", 3, math.radians(65), 1.4, **spark),
        *_ring("blast_wave", 24, 0, **blast, rate=500, size=.35, velocity=(12, 16), spread=1.2),
        *_ring("blast_dome", 8, math.radians(35), math.pi / 8, **blast, rate=250, size=.35, velocity=(9, 12),
               spread=1),
        _emitter("smoke_column", **smoke, duration=3.5, lifetime=6.5, rate=60, size=1.2, velocity=(.6, 1.6),
                 scale_rate=1, elevation=up, volume=1.4),
        *_ring("smoke_billow", 6, math.radians(30), **smoke, duration=1.5, lifetime=4.5, rate=18, size=1.1,
               velocity=(.4, 1.2), scale_rate=1),
    ]
    return f"""<sdf version='1.9'><model name='{name}'>
      <static>true</static><link name='explosion'>
        {"".join(emitters)}
      </link></model></sdf>"""


DEBRIS_PARTS = (
    # name, shape, size, mass, rgb, emissive, burning
    ("body", "box", (.2, .2, .04), .25, (.06, .06, .07), (0, 0, 0), False),
    *((f"arm_{i}", "box", (.22, .03, .03), .05, (.05, .05, .05), (0, 0, 0), False) for i in range(4)),
    *((f"motor_{i}", "cylinder", (.025, .03), .06, (.35, .35, .38), (0, 0, 0), False) for i in range(4)),
    *((f"blade_{i}", "box", (.13, .025, .01), .01, (.08, .08, .09), (0, 0, 0), False) for i in range(4)),
    ("battery", "box", (.11, .05, .035), .15, (.12, .16, .32), (.15, .04, 0), True),
    *((f"chunk_{i}", "box", (.06, .045, .04), .03, (.12, .09, .07), (.9, .3, .05) if i < 2 else (0, 0, 0), i < 2)
      for i in range(4)),
)


def debris_pieces(seed: str) -> list[dict]:
    rng = random.Random(seed)
    pieces = []
    for name, shape, size, mass, rgb, emissive, burning in DEBRIS_PARTS:
        offset = [rng.uniform(-.18, .18), rng.uniform(-.18, .18), rng.uniform(-.06, .1)] if name != "body" else [0, 0, 0]
        # Tiny masses/inertias make DART diverge on contact and crash ODE, so keep them physically sane.
        mass = max(mass, MIN_DEBRIS_MASS)
        if shape == "box":
            x, y, z = (max(.02, value) for value in size)
            inertia = (mass * (y * y + z * z) / 12, mass * (x * x + z * z) / 12, mass * (x * x + y * y) / 12)
        else:
            radius, length = size
            side = mass * (3 * radius * radius + length * length) / 12
            inertia = (side, side, mass * radius * radius / 2)
        inertia = tuple(max(MIN_DEBRIS_INERTIA, value) for value in inertia)
        direction = [offset[0] + rng.uniform(-.3, .3), offset[1] + rng.uniform(-.3, .3), .45 + rng.uniform(0, .4)]
        norm = math.sqrt(sum(value * value for value in direction))
        speed = rng.uniform(3, 7) * min(1.6, (.05 / mass) ** .2)
        pieces.append(dict(
            name=name, shape=shape, size=size, mass=mass, rgb=rgb, emissive=emissive, burning=burning,
            inertia=inertia, offset=offset, rpy=[rng.uniform(-math.pi, math.pi) for _ in range(3)],
            velocity=[speed * value / norm for value in direction],
            spin=[rng.uniform(-14, 14) for _ in range(3)],
        ))
    return pieces


def debris_sdf(name: str, pieces: list[dict]) -> str:
    links = []
    for piece in pieces:
        if piece["shape"] == "box":
            geometry = "<box><size>{} {} {}</size></box>".format(*(max(.02, value) for value in piece["size"]))
        else:
            geometry = "<cylinder><radius>{}</radius><length>{}</length></cylinder>".format(*piece["size"])
        ixx, iyy, izz = piece["inertia"]
        colour = " ".join(map(str, piece["rgb"]))
        trail = _emitter("trail", texture="smoke", gradient="trail", duration=3, lifetime=1.6, rate=30, size=.25,
                         velocity=(.1, .4), scale_rate=.8) if piece["burning"] else ""
        links.append(f"""<link name='{piece["name"]}'>
          <pose>{" ".join(f"{value:.4f}" for value in piece["offset"] + piece["rpy"])}</pose>
          <inertial><mass>{piece["mass"]}</mass>
            <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz></inertia></inertial>
          <collision name='collision'><geometry>{geometry}</geometry>
            <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
              <bounce><restitution_coefficient>0.3</restitution_coefficient></bounce></surface></collision>
          <visual name='visual'><geometry>{geometry}</geometry>
            <material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse>
              <emissive>{" ".join(map(str, piece["emissive"]))} 1</emissive></material></visual>
          {trail}
        </link>""")
    return f"<sdf version='1.9'><model name='{name}'>{''.join(links)}</model></sdf>"


def debris_wrenches(pieces: list[dict], step_size: float) -> list[tuple[str, list[float], list[float]]]:
    """One-step forces/torques that give each piece its launch velocity and spin."""
    return [(piece["name"],
             [piece["mass"] * value / step_size for value in piece["velocity"]],
             # Torque is world-frame and pieces are rotated, so size it for the weakest axis.
             [min(piece["inertia"]) * spin / step_size for spin in piece["spin"]])
            for piece in pieces]


def effect_origin(contact, centre, distance: float = .6) -> tuple[float, float, float]:
    """Move the effect off the hit surface, towards the drone, so particles are not cut by the wall."""
    away = [c - p for c, p in zip(centre, contact)]
    norm = math.sqrt(sum(value * value for value in away))
    if norm < 1e-3:
        away, norm = [0, 0, 1], 1
    return tuple(p + distance * value / norm for p, value in zip(contact, away))


def handle_contacts(message, *, enabled: bool, drones: set[str], handled: set[str], trigger) -> None:
    if not enabled:
        return
    for contact in message.contact:
        sides = (contact.collision1.name.split("::"), contact.collision2.name.split("::"))
        for own, other in (sides, sides[::-1]):
            drone = next((part for part in own if part in drones), None)
            if drone is None or drone in handled or any(part in drones for part in other):
                continue
            if any(part.lower() in GROUND_NAMES or "terrain" in part.lower() for part in other):
                continue
            if any(part.startswith(EFFECT_PREFIX) for part in other):
                continue
            if not contact.position:
                continue
            point = contact.position[0]
            position = (point.x, point.y, point.z)
            if all(math.isfinite(value) for value in position) and trigger(drone, position):
                handled.add(drone)


def _listen_for_contacts(messages) -> None:
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.transport13 import Node

    node = Node()

    def on_contacts(message):
        try:
            messages.put_nowait(message.SerializeToString())
        except queue.Full:
            pass

    if not node.subscribe(Contacts, CONTACT_TOPIC, on_contacts):
        raise RuntimeError(f"cannot subscribe to {CONTACT_TOPIC}")
    threading.Event().wait()


def run(world: str, drone_count: int, model_prefix: str = "x250") -> None:
    # Python subscription callbacks deadlock blocking service requests in the same process,
    # so contacts are received in a child process.
    context = multiprocessing.get_context("spawn")
    messages = context.Queue(maxsize=32)
    listener = context.Process(target=_listen_for_contacts, args=(messages,), daemon=True)
    listener.start()

    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node

    node = Node()
    handled: set[str] = set()
    drones = {f"{model_prefix}_{number}" for number in range(1, drone_count + 1)}
    effects: dict[str, float] = {}
    pending_kicks: dict[str, tuple[float, list[dict]]] = {}
    step_size = [DEFAULT_STEP_SIZE]
    stats_seen = threading.Event()
    write_effect_textures()
    wrench_publisher = node.advertise(f"/world/{world}/wrench", EntityWrench)

    def on_stats(message):
        seconds = message.step_size.sec + message.step_size.nsec * 1e-9
        if seconds > 0:
            step_size[0] = seconds
            stats_seen.set()

    # Live subscriptions stall this process's service requests, so read the step size once.
    stats_topic = f"/world/{world}/stats"
    if node.subscribe(WorldStatistics, stats_topic, on_stats):
        stats_seen.wait(10)
        node.unsubscribe(stats_topic)
    print(f"collision_feedback: physics step {step_size[0]} s", flush=True)

    def request(service, message) -> bool:
        success, response = node.request(f"/world/{world}/{service}", message, type(message), Boolean, 5000)
        return success and response.data

    def scene_models():
        success, scene = node.request(f"/world/{world}/scene/info", Empty(), Empty, Scene, 5000)
        return {model.name: model for model in scene.model} if success else None

    def model_exists(name):
        models = scene_models()
        return None if models is None else name in models

    def spawn(name, sdf, position) -> bool:
        factory = EntityFactory(name=name, sdf=sdf)
        factory.pose.position.x, factory.pose.position.y, factory.pose.position.z = position
        factory.pose.orientation.w = 1
        return request("create", factory) or model_exists(name) is True

    def trigger(drone, position) -> bool:
        name = f"catswarm_explosion_{drone}"
        model = (scene_models() or {}).get(drone)
        centre = (model.pose.position.x, model.pose.position.y, model.pose.position.z) if model else position
        if not spawn(name, explosion_sdf(name), effect_origin(position, centre)):
            print(f"collision_feedback: could not create explosion for {drone}", flush=True)
            return False
        if not request("remove", Entity(name=drone, type=Entity.MODEL)) and model_exists(drone) is not False:
            request("remove", Entity(name=name, type=Entity.MODEL))
            print(f"collision_feedback: could not remove {drone}", flush=True)
            return False
        effects[name] = time.monotonic() + EXPLOSION_SECONDS
        debris = f"catswarm_debris_{drone}"
        pieces = debris_pieces(debris)
        if spawn(debris, debris_sdf(debris, pieces), centre):
            effects[debris] = time.monotonic() + DEBRIS_SECONDS
            pending_kicks[debris] = (time.monotonic() + 3, pieces)
        else:
            print(f"collision_feedback: could not create debris for {drone}", flush=True)
        print(f"collision_feedback: {drone} destroyed after contact; explosion at {position}", flush=True)
        return True

    def kick(name, pieces) -> None:
        for link, force, torque in debris_wrenches(pieces, step_size[0]):
            message = EntityWrench()
            message.entity.name = f"{name}::{link}"
            message.entity.type = Entity.LINK
            message.wrench.force.x, message.wrench.force.y, message.wrench.force.z = force
            message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z = torque
            wrench_publisher.publish(message)
        print(f"collision_feedback: launched {len(pieces)} debris pieces of {name}", flush=True)

    print("collision_feedback: ready", flush=True)
    while True:
        if not listener.is_alive():
            raise RuntimeError("contact listener exited")
        try:
            message = Contacts.FromString(messages.get(timeout=0.1))
        except queue.Empty:
            message = None
        if message is not None:
            handle_contacts(message, enabled=CONTROL_FILE.is_file(), drones=drones, handled=handled, trigger=trigger)
        for name, (deadline, pieces) in list(pending_kicks.items()):
            if model_exists(name):
                kick(name, pieces)
                del pending_kicks[name]
            elif time.monotonic() >= deadline:
                del pending_kicks[name]
        for name, deadline in list(effects.items()):
            if time.monotonic() >= deadline and request("remove", Entity(name=name, type=Entity.MODEL)):
                del effects[name]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare-world", nargs=2, metavar=("SOURCE", "OUTPUT"))
    parser.add_argument("--world", default="default")
    parser.add_argument("--num", type=int, default=1)
    parser.add_argument("--model-prefix", default="x250")
    args = parser.parse_args()
    if args.prepare_world:
        source, output = map(Path, args.prepare_world)
        output.write_text(prepare_world_sdf(source.read_text()), encoding="utf-8")
    else:
        run(args.world, args.num, args.model_prefix)


if __name__ == "__main__":
    main()