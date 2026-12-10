"""Checks for command reconstruction and delayed bag delivery in the timing replay."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import rospy
from sensor_msgs.msg import JointState


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/analysis/benchmark_hand_ik.py"
SPEC = importlib.util.spec_from_file_location("benchmark_hand_ik", SCRIPT)
benchmark = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(benchmark)


class TestBenchmarkHandIK(unittest.TestCase):
    def test_command_selection_uses_publication_time_when_bag_delivery_is_late(self):
        ns = "/robot"
        old = JointState()
        old.header.stamp = rospy.Time.from_sec(9.8)
        old.name, old.position = ["joint"], [1.0]
        new = JointState()
        new.header.stamp = rospy.Time.from_sec(10.019)
        new.name, new.position = ["joint"], [2.0]
        events = [
            (ns + "/uav/baselink/odom", object(), 9.9),
            (ns + "/whole_body/joint_torque", object(), 9.9),
            (ns + "/whole_body/contacts/hook/force", object(), 9.9),
            (ns + "/joint_states", old, 9.9),
            (ns + "/arm_joints_ctrl", old, 9.9),
            (ns + "/uav/baselink/odom", object(), 10.025),
            (ns + "/arm_joints_ctrl", new, 10.03),
        ]

        class Bag:
            def __init__(self, *a):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *a):
                pass

            def read_messages(self, **kwargs):
                return (
                    (topic, msg, rospy.Time.from_sec(t)) for topic, msg, t in events
                )

        with patch.object(benchmark.rosbag, "Bag", Bag):
            times, samples = benchmark.load_samples(
                "unused", [{"t": "10.02"}, {"t": "10.04"}], ns, "hook"
            )
        np.testing.assert_allclose(times, [10.0, 10.02])
        self.assertEqual(samples[0]["commands"]["joint"], 1.0)
        self.assertEqual(samples[1]["commands"]["joint"], 2.0)
        # Sensor inputs still use receipt time, independently of command stamps.
        self.assertEqual(samples[1]["joints"]["joint"], 1.0)

    def test_translation_reconstruction_preserves_recorded_tip(self):
        # An affine FK fixture exercises the root translation convention while
        # retaining the commanded pitch/joints, without needing a robot model.
        class IK:
            joint_names = ["a", "b", "c", "d", "e", "f"]

            def features(self, x):
                return SimpleNamespace(tip=x[:2] + np.array([x[3] + 0.2, x[6] - 0.1]))

        follower = SimpleNamespace(ik=IK())
        sample = {"commands": dict(zip(IK.joint_names, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]))}
        row = {"ik_pitch": "0.02", "ik_u": "-0.65", "ik_z": "0.75"}
        benchmark.restore_command(follower, row, sample)
        np.testing.assert_allclose(follower.f.tip, [-0.65, 0.75])
        np.testing.assert_allclose(follower.x[2:], [0.02, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def test_same_clock_commands_are_disambiguated_by_recorded_fk(self):
        class IK:
            joint_names = ["a", "b", "c", "d", "e", "f"]

            def features(self, x):
                return SimpleNamespace(
                    tip=x[:2] + [x[3], x[6]],
                    tip_angle=float(x[2] + sum(x[6:])),
                    hook=x[:2],
                )

        follower = SimpleNamespace(ik=IK())
        correct = dict(zip(IK.joint_names, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]))
        wrong = dict(correct, f=0.61)
        sample = dict(commands=wrong, command_candidates=[wrong, correct])
        row = dict(
            ik_pitch="0.02",
            ik_u="0.6",
            ik_z="0.75",
            ik_angle="1.52",
            ik_hook_u="0.5",
            ik_hook_z="0.35",
        )
        benchmark.restore_command(follower, row, sample)
        np.testing.assert_allclose(follower.x[3:], list(correct.values()))


if __name__ == "__main__":
    unittest.main()
