"""Check the collision guard and servo motion used by animate_spyder.py."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import simulate_spyder as sim

try:
    import fcl  # noqa: F401
    import animate_spyder as anim
except ImportError:  # python-fcl is only needed for the animation.
    anim = None


@unittest.skipIf(anim is None, "python-fcl is not installed")
class GuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sim.connect(True, False)
        cls.robot = sim.Spyder(position=(0, 0, sim.HELD_HEIGHT), fixed_base=True)
        cls.guard = anim.CollisionGuard(cls.robot)
        cls.home = {name: 0.0 for name in cls.robot.joints}

    @classmethod
    def tearDownClass(cls):
        p.disconnect()

    def test_loads_every_shell_of_main_stl(self):
        report = json.loads((Path(anim.ROOT) / "spyder_report.json").read_text(encoding="utf-8"))
        self.assertEqual(sum(len(items) for items in self.guard.objects.values()), report["source_shells"])

    def test_guard_kinematics_match_bullet(self):
        rng = np.random.default_rng(3)
        angles = {name: rng.uniform(*self.robot.limits[name]) for name in self.robot.joints}
        self.robot.pose(angles)
        body = np.linalg.inv(anim.matrix(*self.robot.body_pose()))
        transforms = self.guard.transforms(angles)
        for link in self.guard.bodies[1:]:
            state = p.getLinkState(self.robot.id, self.robot.links[link], computeForwardKinematics=True)
            np.testing.assert_allclose(body @ anim.matrix(*state[4:6]), transforms[link], atol=1e-6)
        self.robot.pose(self.home)

    def test_home_pose_is_clear_with_nothing_ignored(self):
        self.assertEqual(self.guard.ignored, set())
        self.assertEqual(self.guard.contacts(self.home), [])

    def test_each_front_right_joint_reaches_both_limits_alone(self):
        for joint in ("fr_coxa_yaw", "fr_femur_pitch", "fr_tibia_pitch"):
            for end in self.robot.limits[joint]:
                self.assertEqual(self.guard.contacts({**self.home, joint: end}), [], (joint, end))

    def test_knee_past_its_limit_touches_its_own_leg(self):
        found = self.guard.contacts({**self.home, "fr_tibia_pitch": math.radians(55)})
        self.assertIn(("fr_leg_cover", "fr_foot"), [tuple(sorted(c[:2], reverse=True)) for c in found])

    def test_neighbouring_hips_stop_where_the_feet_meet(self):
        angles, stopped = dict(self.home), {}
        for step in range(1, 56):
            target = math.radians(step)
            angles, stopped = self.guard.limit(angles, {**angles, "fr_coxa_yaw": -target, "mr_coxa_yaw": target})
            if stopped:
                break
        self.assertTrue(stopped)
        joint, contact = next(iter(stopped.items()))
        self.assertEqual(set(contact[:2]), {"fr_foot", "mr_foot"})
        self.assertTrue(30 < abs(math.degrees(angles[joint])) < 45)
        self.assertEqual(self.guard.contacts(angles), [])
        nudged = dict(angles)
        nudged[joint] += math.copysign(math.radians(0.1), angles[joint])
        self.assertNotEqual(self.guard.contacts(nudged), [])
        self.guard.place(self.home)

    def test_servo_motion_respects_speed_and_acceleration_and_arrives(self):
        motion = anim.ServoMotion(self.robot)
        angles, targets = dict(self.home), {**self.home, "fr_femur_pitch": math.radians(60)}
        velocities = []
        for _ in range(240):
            new = motion.step(angles, targets, anim.CONTROL_STEP)
            velocities.append((new["fr_femur_pitch"] - angles["fr_femur_pitch"]) / anim.CONTROL_STEP)
            angles = new
        speed = self.robot.speed["fr_femur_pitch"]
        self.assertLessEqual(max(velocities), speed + 1e-9)
        self.assertGreater(max(velocities), 0.95 * speed)
        changes = np.diff([0.0] + velocities[:20])
        self.assertLessEqual(changes.max(), anim.SERVO_ACCELERATION * anim.CONTROL_STEP + 1e-9)
        self.assertAlmostEqual(angles["fr_femur_pitch"], math.radians(60), places=9)
        self.assertEqual(angles["fr_coxa_yaw"], 0.0)

    def test_sequence_rejects_unknown_joints_and_expands_all(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "moves.json"
            path.write_text(json.dumps([{"set": {"all": 10}, "hold": 0.2}]), encoding="utf-8")
            (targets, hold), = anim.load_sequence(path, list(self.robot.joints))
            self.assertEqual(len(targets), 18)
            self.assertAlmostEqual(hold, 0.2)
            path.write_text(json.dumps([{"set": {"fr_knee": 10}}]), encoding="utf-8")
            with self.assertRaises(ValueError):
                anim.load_sequence(path, list(self.robot.joints))


@unittest.skipIf(anim is None, "python-fcl is not installed")
class AnimationRunTests(unittest.TestCase):
    def test_built_in_sequence_stops_the_two_hips_and_finishes(self):
        events = anim.animate(direct=True, loop=False, quiet=True)
        self.assertEqual({event["joint"] for event in events}, {"fr_coxa_yaw", "mr_coxa_yaw"})
        for event in events:
            self.assertLess(abs(event["angle_deg"]), abs(event["target_deg"]))


if __name__ == "__main__":
    unittest.main()
