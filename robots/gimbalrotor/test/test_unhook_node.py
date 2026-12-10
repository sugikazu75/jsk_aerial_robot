"""The standalone exit runs independently of other motion-node management."""

from contextlib import ExitStack
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import rospy
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "standalone_unhook_test", PACKAGE / "scripts/execution/unhook.py"
)
node = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(node)


class TestUnhookNode(unittest.TestCase):
    def setUp(self):
        self.p = yaml.safe_load(
            (PACKAGE / "config/quad_with_dual_arm/unhook.yaml").read_text()
        )
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        for name in ["loginfo", "logwarn", "logwarn_throttle"]:
            self.stack.enter_context(patch.object(rospy, name))
        self.stack.enter_context(
            patch.object(rospy, "get_name", return_value="/gimbalrotor/unhook_999")
        )
        self.stack.enter_context(patch.object(rospy, "is_shutdown", return_value=False))

    def test_configuration_and_frame_validation(self):
        self.assertEqual(set(self.p), node.KEYS)
        data = dict(frames=[dict(contacts={}), dict(contacts={"hook": []})])
        self.assertEqual(node.hook_index(data, "hook"), 1)
        with self.assertRaises(ValueError):
            node.hook_index(data, 10)
        with self.assertRaises(ValueError):
            node.hook_index(dict(frames=[dict(contacts={})]), "hook")

    def test_main_runs_without_any_accuracy_node(self):
        with ExitStack() as mocks:
            mocks.enter_context(patch.object(rospy, "init_node"))
            mocks.enter_context(
                patch.object(rospy, "get_namespace", return_value="/gimbalrotor/")
            )
            mocks.enter_context(
                patch.object(rospy, "get_param", return_value="<robot/>")
            )
            mocks.enter_context(patch.object(node, "load_params", return_value=self.p))
            mocks.enter_context(
                patch.object(
                    node.json,
                    "load",
                    return_value=dict(frames=[dict(contacts={"hook": []})]),
                )
            )
            robot = SimpleNamespace(HOVER_STATE=5, getFlightState=lambda: 5)
            mocks.enter_context(
                patch.object(node, "GimbalrotorInterface", return_value=robot)
            )
            mocks.enter_context(patch.object(node, "JointStates"))
            targets = SimpleNamespace(time_of=lambda _: 17.0)
            mocks.enter_context(patch.object(node, "Targets", return_value=targets))
            mocks.enter_context(patch.object(node, "RecoveryTrajectoryPlayer"))
            exit_run = mocks.enter_context(
                patch.object(node, "run_unhook", return_value=True)
            )
            node.main()
            self.assertEqual(exit_run.call_args.args[1], robot)
            self.assertEqual(exit_run.call_args.args[3:], (targets, 17.0, True))


if __name__ == "__main__":
    unittest.main()
