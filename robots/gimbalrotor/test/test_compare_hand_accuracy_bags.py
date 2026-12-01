"""Position statistics, missing observations and actual bag reading; no master."""

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/analysis/compare_hand_accuracy_bags.py"
SPEC = importlib.util.spec_from_file_location("bag_accuracy", SCRIPT)
analysis = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(analysis)


def sample(t, phase="measure", index=0, rep=0):
    return dict(t=t, phase=phase, index=index, rep=rep, goal_x_world=0,
                goal_y_world=0, goal_z_world=0, meas_x=0, meas_y=0,
                meas_z_world=0, target_converged=1, qp_ok=1,
                ik_x_world=0.0005, ik_y_world=0, ik_z_world=0,
                tau_joint=0.995, tau_limit_joint=1, contact_fz=2)


class TestBagAccuracy(unittest.TestCase):
    def test_bias_fluctuation_and_rmse_are_distinct(self):
        result = analysis.vector_stats([[1, 2, 0], [3, 2, 0]])
        self.assertAlmostEqual(result["rms"], 3)
        self.assertAlmostEqual(result["bias"], np.sqrt(8))
        self.assertAlmostEqual(result["std"], 1)

    def test_windows_exclude_return_and_do_not_bridge_missing_samples(self):
        rows = [sample(1, "move"), sample(2), sample(2.02), sample(4),
                sample(4.02), sample(4.04, rep=-1)]
        windows = analysis.measurement_windows(rows, 0.1)
        self.assertEqual([(w["start"], w["end"]) for w in windows], [(2, 2.02), (4, 4.02)])

    def test_real_bag_native_points_old_windows_and_plot(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "experiment.bag"
            topic = "/gimbalrotor/mocap_node/markers/id_1/point"
            with rosbag.Bag(str(path), "w") as bag:
                for t in np.arange(10, 10.101, 0.02):
                    bag.write("/gimbalrotor/hand_accuracy_test/sample",
                              String(data=json.dumps(sample(float(t)))), rospy.Time.from_sec(t))
                for t, x in [(10.01, 0.001), (10.09, 0.003), (11.0, 99)]:
                    msg = PointStamped()
                    msg.header.stamp = rospy.Time.from_sec(t)
                    msg.header.frame_id = "world"
                    msg.point.x = x
                    bag.write(topic, msg, msg.header.stamp)
            config = dict(label="hover", bag=str(path), point_topics=[topic], expected_point_rate=100)
            result = analysis.load_run(config)
            position = result["targets"][0]["position"]
            self.assertEqual(position["samples"], 2)  # not the IK sample count, no interpolation
            self.assertAlmostEqual(position["rms"], np.sqrt(5))
            self.assertAlmostEqual(position["bias"], 2)
            self.assertAlmostEqual(position["std"], 1)
            self.assertAlmostEqual(result["targets"][0]["ik_position"]["rms"], 0.5)
            self.assertAlmostEqual(result["targets"][0]["tracking_position"]["rms"], np.sqrt(3.25))
            self.assertAlmostEqual(result["targets"][0]["coverage"], 0.2)
            self.assertEqual(result["targets"][0]["controller"]["torque_saturated"], 1)
            analysis.plot([result], Path(directory) / "comparison.png")
            self.assertTrue((Path(directory) / "comparison.png").is_file())
            json.dumps(result, allow_nan=False)
            # Explicit windows use bag-relative seconds and do not require CSV or metadata.
            config["windows"] = [dict(start=0, end=0.1, index=0, goal=[0, 0, 0])]
            old = analysis.load_run(config)
            self.assertEqual(old["all_position"]["samples"], 2)
            config["frame_id"] = "different_world"
            with self.assertRaisesRegex(ValueError, "unexpected frame"):
                analysis.load_run(config)

    def test_missing_marker_stays_missing(self):
        result = analysis.evaluate(dict(label="hover"), [], [],
                                   [dict(start=0, end=5, index=0, goal=[0, 0, 0])], [])
        self.assertEqual(result["targets"][0]["position"]["samples"], 0)
        self.assertIsNone(result["targets"][0]["position"]["rms"])
        json.dumps(result, allow_nan=False)


if __name__ == "__main__":
    unittest.main()
