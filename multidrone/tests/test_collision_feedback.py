import math
import multiprocessing
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

HARMONIC = Path(__file__).resolve().parents[1] / "harmonic"
sys.path.insert(0, str(HARMONIC))

from collision_feedback import (  # noqa: E402
    CONTACT_TOPIC, CONTROL_FILE, GRADIENTS, add_contact_sensors, debris_pieces, debris_sdf, debris_wrenches,
    effect_origin, explosion_sdf, handle_contacts, prepare_world_sdf, write_effect_textures,
)


def contacts(other="scan_car_0::body::collision", *, reverse=False, position=(1, 2, 3)):
    own = "x500_1::base_link::collision"
    first, second = (other, own) if reverse else (own, other)
    contact = SimpleNamespace(
        collision1=SimpleNamespace(name=first), collision2=SimpleNamespace(name=second),
        position=[SimpleNamespace(x=position[0], y=position[1], z=position[2])],
    )
    return SimpleNamespace(contact=[contact])


def watch_debris(world, travel):
    """Track how far debris flew; runs in a child because Python subscriptions stall requests."""
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    node = Node()

    def on_poses(message):
        for pose in message.pose:
            if pose.name in ("battery", "chunk_0", "arm_0"):
                travel.value = max(travel.value, math.hypot(pose.position.x, pose.position.y))

    node.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", on_poses)
    threading.Event().wait()


class CollisionFeedbackTests(unittest.TestCase):
    def test_launchers_forward_the_setting_and_start_the_worker(self):
        launcher = HARMONIC.parents[1] / "runSimHarmonicMulti.sh"
        self.assertIn('--env="CATSWARM_COLLISION_FEEDBACK=${CATSWARM_COLLISION_FEEDBACK:-0}"', launcher.read_text())
        sitl = (HARMONIC / "sitl_multiple_run_gz.sh").read_text()
        self.assertIn('collision_feedback.py" --prepare-world', sitl)
        self.assertIn('collision_feedback.py" --world', sitl)
        self.assertIn(str(CONTROL_FILE), sitl)

    def test_world_plugins_are_added_once_without_removing_existing_content(self):
        original = "<sdf version='1.9'><world name='default'><plugin name='physics'/><model name='car'/></world></sdf>"
        root = ET.fromstring(prepare_world_sdf(prepare_world_sdf(original)))
        self.assertEqual(len(root.findall("world/plugin")), 4)
        self.assertIsNotNone(root.find("world/model[@name='car']"))

    def test_pluginless_world_keeps_required_simulation_and_px4_sensors(self):
        root = ET.fromstring(prepare_world_sdf("<sdf version='1.9'><world name='default'/></sdf>"))
        names = {plugin.get("name") for plugin in root.findall("world/plugin")}
        required = {f"gz::sim::systems::{name}" for name in (
            "Physics", "UserCommands", "SceneBroadcaster", "Sensors", "Imu",
            "AirPressure", "Magnetometer", "NavSat", "Contact", "ParticleEmitter", "ApplyLinkWrench",
        )}
        self.assertTrue(required <= names, f"missing systems: {required - names}")

    def test_contact_sensors_cover_each_collision_but_not_visual_only_links(self):
        model = ET.fromstring("<model><link name='body'><collision name='one'/><collision name='two'/></link><link name='camera'/></model>")
        add_contact_sensors(model)
        self.assertEqual([node.text for node in model.findall("link/sensor/contact/collision")], ["one", "two"])
        self.assertEqual(model.findtext("link/sensor/contact/topic"), CONTACT_TOPIC)
        self.assertEqual(len(model.findall("link/sensor")), 1)

    def test_disabled_contacts_do_nothing(self):
        calls = []
        handled = set()
        handle_contacts(contacts(), enabled=False, drones={"x500_1"}, handled=handled, trigger=lambda *args: calls.append(args))
        self.assertEqual(calls, [])
        self.assertEqual(handled, set())

    def test_contact_either_way_triggers_once_per_drone(self):
        for reverse in (False, True):
            calls = []
            handled = set()
            def trigger(*args):
                calls.append(args)
                return True
            for attempt in range(3):
                handle_contacts(contacts(reverse=reverse), enabled=True, drones={"x500_1"}, handled=handled, trigger=trigger)
            self.assertEqual(calls, [("x500_1", (1, 2, 3))])
            self.assertEqual(handled, {"x500_1"})

    def test_landing_self_contact_and_other_drones_are_ignored(self):
        for other in ("ground_plane::link::collision", "terrain::link::collision", "x500_1::rotor::collision",
                      "x500_2::body::collision", "catswarm_debris_x500_2::arm_0::collision"):
            calls = []
            handle_contacts(contacts(other), enabled=True, drones={"x500_1", "x500_2"}, handled=set(), trigger=lambda *args: calls.append(args))
            self.assertEqual(calls, [], other)

    def test_failed_effect_can_retry_and_disabled_mode_can_be_enabled_later(self):
        handled = set()
        for enabled, success in ((False, True), (True, False)):
            handle_contacts(contacts(), enabled=enabled, drones={"x500_1"}, handled=handled, trigger=lambda *args: success)
            self.assertEqual(handled, set())
        handle_contacts(contacts(), enabled=True, drones={"x500_1"}, handled=handled, trigger=lambda *args: True)
        self.assertEqual(handled, {"x500_1"})

    def test_missing_and_invalid_contact_positions_are_ignored(self):
        message = contacts()
        message.contact[0].position = []
        for invalid in (message, contacts(position=(float("nan"), 0, 0))):
            calls = []
            handle_contacts(invalid, enabled=True, drones={"x500_1"}, handled=set(), trigger=lambda *args: calls.append(args))
            self.assertEqual(calls, [])

    def test_explosion_is_visual_only_with_fire_smoke_and_blast_wave(self):
        root = ET.fromstring(explosion_sdf("catswarm_explosion_x500_1"))
        self.assertEqual(root.findtext("model/static"), "true")
        self.assertIsNone(root.find(".//collision"))
        emitters = root.findall(".//particle_emitter")
        names = [emitter.get("name") for emitter in emitters]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(sum(name.startswith("blast_wave") for name in names), 24)
        self.assertTrue({"flash", "fireball", "smoke_column"} <= set(names))
        for emitter in emitters:
            self.assertEqual(emitter.findtext("particle_scatter_ratio"), "0")
            self.assertTrue(emitter.findtext("color_range_image").endswith("_gradient.png"))
            self.assertLessEqual(float(emitter.findtext("duration")), 3.5)
        # Ogre2 ignores color_start/end; smoke must stay invisible while the fire burns.
        smoke = GRADIENTS["smoke"]
        self.assertEqual(smoke[0][-1], 0)
        self.assertGreater(next(key[0] for key in smoke if key[-1] > 0), 0.1)
        self.assertEqual(GRADIENTS["fire"][-1][-1], 0)

    def test_debris_breaks_drone_into_launched_physical_pieces(self):
        pieces = debris_pieces("catswarm_debris_x500_1")
        self.assertEqual(pieces, debris_pieces("catswarm_debris_x500_1"))
        root = ET.fromstring(debris_sdf("catswarm_debris_x500_1", pieces))
        self.assertIsNone(root.find("model/static"))
        links = root.findall("model/link")
        self.assertGreaterEqual(len(links), 15)
        for link in links:
            self.assertIsNotNone(link.find("collision/geometry"), link.get("name"))
            self.assertGreater(float(link.findtext("inertial/mass")), 0)
        self.assertGreater(len(root.findall(".//particle_emitter")), 0, "burning pieces trail smoke")
        step = 0.004
        for piece, (name, force, torque) in zip(pieces, debris_wrenches(pieces, step)):
            self.assertEqual(name, piece["name"])
            velocity = [value * step / piece["mass"] for value in force]
            for got, want in zip(velocity, piece["velocity"]):
                self.assertAlmostEqual(got, want)
            self.assertGreater(velocity[2], 0, "pieces are thrown up and out")
            self.assertTrue(2 < sum(value * value for value in velocity) ** .5 < 15)

    def test_effect_starts_off_the_hit_surface_towards_the_drone(self):
        self.assertEqual(effect_origin((1, 0, 3), (0.4, 0, 3)), (0.4, 0.0, 3.0))
        self.assertEqual(effect_origin((1, 2, 3), (1, 2, 3)), (1.0, 2.0, 3.6))

    def test_generated_textures_are_valid_rgba_pngs(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            write_effect_textures(folder)
            images = {path.name: path.read_bytes() for path in folder.iterdir()}
        self.assertEqual(len(images), 3 + len(GRADIENTS))
        for name, image in images.items():
            self.assertEqual(image[:8], b"\x89PNG\r\n\x1a\n")
            expected = (64, 1, 8, 6) if name.endswith("_gradient.png") else (64, 64, 8, 6)
            self.assertEqual(struct.unpack(">IIBB", image[16:26]), expected, name)


@unittest.skipUnless(os.environ.get("CATSWARM_TEST_GZ") == "1", "requires the isolated Harmonic test container")
class GazeboCollisionTests(unittest.TestCase):
    def test_real_contact_toggle_removal_and_effect_cleanup(self):
        from gz.msgs10.contacts_pb2 import Contacts
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.scene_pb2 import Scene
        from gz.transport13 import Node

        os.environ["GZ_PARTITION"] = f"catswarm_collision_test_{os.getpid()}"
        world = "collision_feedback_test"
        root = ET.fromstring(f"""<sdf version='1.9'><world name='{world}'>
          <physics name='physics' type='ignored'><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
          <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
          <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
          <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
          <model name='obstacle'><static>true</static><pose>0 0 0.25 0 0 0</pose><link name='body'>
            <collision name='collision'><geometry><box><size>2 2 0.5</size></box></geometry></collision>
            <visual name='visual'><geometry><box><size>2 2 0.5</size></box></geometry></visual>
          </link></model>
          <model name='x500_1'><pose>0 0 1.2 0 0 0</pose><link name='base_link'>
            <inertial><mass>1</mass><inertia><ixx>0.04</ixx><iyy>0.04</iyy><izz>0.04</izz></inertia></inertial>
            <collision name='collision'><geometry><box><size>0.5 0.5 0.5</size></box></geometry></collision>
            <visual name='visual'><geometry><box><size>0.5 0.5 0.5</size></box></geometry></visual>
          </link></model>
        </world></sdf>""")
        add_contact_sensors(root.find("world/model[@name='x500_1']"))
        node = Node()
        contact_seen = threading.Event()
        node.subscribe(Contacts, CONTACT_TOPIC, lambda message: contact_seen.set() if message.contact else None)
        context = multiprocessing.get_context("spawn")
        debris_travel = context.Value("d", 0.0)
        watcher = context.Process(target=watch_debris, args=(world, debris_travel), daemon=True)

        def names():
            success, scene = node.request(f"/world/{world}/scene/info", Empty(), Empty, Scene, 1000)
            return {model.name for model in scene.model} if success else None

        def wait_until(predicate, timeout=15):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if predicate():
                    return True
                threading.Event().wait(0.05)
            return False

        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            world_path = folder / "world.sdf"
            world_path.write_text(prepare_world_sdf(ET.tostring(root, encoding="unicode")))
            CONTROL_FILE.unlink(missing_ok=True)
            processes = []
            with (folder / "gazebo.log").open("w") as gazebo_log, (folder / "feedback.log").open("w") as feedback_log:
                try:
                    processes.append(subprocess.Popen(["gz", "sim", "-v", "4", "-s", "-r", str(world_path)],
                                                      stdout=gazebo_log, stderr=subprocess.STDOUT, start_new_session=True))
                    processes.append(subprocess.Popen([sys.executable, str(HARMONIC / "collision_feedback.py"), "--world", world, "--num", "1"],
                                                      stdout=feedback_log, stderr=subprocess.STDOUT, start_new_session=True))
                    if not contact_seen.wait(20):
                        for command in (["gz", "topic", "-l"], ["gz", "service", "-l"]):
                            result = subprocess.run(command, capture_output=True, text=True, timeout=5)
                            print(" ".join(command), result.stdout, result.stderr, flush=True)
                        self.fail(f"real physics contact was not published; server exit={processes[0].poll()}")
                    node.unsubscribe(CONTACT_TOPIC)
                    watcher.start()
                    self.assertTrue(wait_until(lambda: "x500_1" in (names() or set())),
                                    "disabled mode must leave the drone visible")
                    CONTROL_FILE.touch()
                    def effect_visible():
                        current = names()
                        return (current is not None and "x500_1" not in current
                                and {"catswarm_explosion_x500_1", "catswarm_debris_x500_1"} <= current)
                    self.assertTrue(wait_until(effect_visible), "enabled contact did not spawn an explosion and debris")
                    self.assertTrue(wait_until(lambda: debris_travel.value > 0.8, 5),
                                    f"debris was not launched (max horizontal travel {debris_travel.value:.2f} m)")
                    launched = debris_travel.value
                    CONTROL_FILE.unlink()
                    def effect_cleaned():
                        current = names()
                        return current is not None and current == {"obstacle"}
                    self.assertTrue(wait_until(effect_cleaned, 25), "explosion/debris models were not cleaned up")
                    print(f"Real Gazebo contact, live toggle, drone removal, debris launch "
                          f"(>{launched:.1f} m), and effect cleanup: OK")
                except Exception:
                    print((folder / "gazebo.log").read_text())
                    print((folder / "feedback.log").read_text())
                    raise
                finally:
                    if watcher.is_alive():
                        watcher.terminate()
                    for process in reversed(processes):
                        if process.poll() is None:
                            os.killpg(process.pid, signal.SIGTERM)
                            try:
                                process.wait(timeout=10)
                            except subprocess.TimeoutExpired:
                                os.killpg(process.pid, signal.SIGKILL)
                                process.wait(timeout=5)
                    CONTROL_FILE.unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()