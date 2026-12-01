"""The standalone exit takes ownership without modifying the accuracy node."""

from contextlib import ExitStack
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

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

    def test_stops_known_motion_publishers_before_claiming_control(self):
        owners = ["/gimbalrotor/hand_accuracy_test", "/gimbalrotor/perching_task"]

        def state():
            return [
                [
                    ("/gimbalrotor/uav/nav", owners.copy()),
                    ("/rosout", ["/gimbalrotor/controller"]),
                ],
                [],
                [],
            ]

        def stop(nodes):
            self.assertEqual(nodes, sorted(owners))
            owners.clear()

        kill = Mock(side_effect=stop)
        with patch.object(node.time, "sleep"):
            self.assertTrue(
                node.stop_motion_publishers(
                    "/gimbalrotor",
                    self.p,
                    master=SimpleNamespace(getSystemState=state),
                    stop_nodes=kill,
                )
            )
        kill.assert_called_once()

    def test_waits_for_actual_unregistration_after_shutdown_request(self):
        count = [0]

        def state():
            count[0] += 1
            names = ["/gimbalrotor/hand_accuracy_test"] if count[0] < 3 else []
            return [[("/gimbalrotor/arm_joints_ctrl", names)], [], []]

        kill = Mock()
        with patch.object(node.time, "sleep"):
            self.assertTrue(
                node.stop_motion_publishers(
                    "/gimbalrotor",
                    self.p,
                    master=SimpleNamespace(getSystemState=state),
                    stop_nodes=kill,
                )
            )
        self.assertEqual(count[0], 4)
        self.assertEqual(kill.call_count, 2)

    def test_unknown_command_publisher_is_not_killed_or_ignored(self):
        count = [0]

        def state():
            count[0] += 1
            names = ["/gimbalrotor/custom_motion"] if count[0] < 3 else []
            return [[("/gimbalrotor/uav/nav", names)], [], []]

        kill = Mock()
        with patch.object(node.time, "sleep"):
            self.assertTrue(
                node.stop_motion_publishers(
                    "/gimbalrotor",
                    self.p,
                    master=SimpleNamespace(getSystemState=state),
                    stop_nodes=kill,
                )
            )
        self.assertEqual(count[0], 4)
        kill.assert_not_called()

    def test_second_unhook_does_not_restart_or_stop_the_first_one(self):
        master = SimpleNamespace(
            getSystemState=lambda: [[("/rosout", ["/gimbalrotor/unhook_123"])], [], []]
        )
        kill = Mock()
        self.assertFalse(
            node.stop_motion_publishers("/gimbalrotor", self.p, master, kill)
        )
        kill.assert_not_called()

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
                patch.object(node, "stop_motion_publishers", return_value=True)
            )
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
