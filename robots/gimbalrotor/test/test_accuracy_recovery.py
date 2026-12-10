"""Failure injection for startup, measurement, and persistent unhook; no ROS master."""

from contextlib import ExitStack
import importlib.util
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
import yaml

from gimbalrotor.accuracy_recovery import RecoveryTrajectoryPlayer
from gimbalrotor.hanging_follower import HangingFollower, switch_contact


PACKAGE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "accuracy_recovery_test_node", PACKAGE / "scripts/execution/hand_accuracy_test.py"
)
node = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(node)


class Clock:
    def __init__(self):
        self.now = 10.0
        self.wall = 0.0
        self.on_sleep = lambda: None

    def sleep(self, duration):
        self.now += duration
        self.wall += duration
        self.on_sleep()


class Robot:
    HOVER_STATE = 5
    robot_ns = "/gimbalrotor"

    def __init__(self, clock):
        self.clock = clock
        self.state, self.age = 5, 0.0
        self.cog = np.zeros(3)
        self.rot = np.array([0.0, 0.0, 0.0, 1.0])
        self.joints = dict(front_arm_joint1=0.0, back_arm_joint1=0.0)
        self.commands = []

    def getFlightState(self):
        return self.state

    def getBaseOdom(self):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=rospy.Time.from_sec(self.clock.now - self.age))
        )

    getCogOdom = getBaseOdom

    def getCogPos(self):
        return self.cog

    def getBaseRot(self):
        return self.rot

    def getCogLinVel(self):
        return np.zeros(3)

    def sendCogTarget(self, cog, vel, rot):
        self.cog, self.rot = np.array(cog), np.array(rot)
        self.commands.append((self.clock.now, np.array(cog), np.array(vel)))
        return self.state == self.HOVER_STATE

    def sendJointTarget(self, names, joints):
        self.joints.update(zip(names, joints))

    def waitForState(self, state):
        return self.state == state


class TestAccuracyRecovery(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.robot = Robot(self.clock)
        self.stack = ExitStack()
        for name in [
            "loginfo",
            "logwarn",
            "logerr",
            "logwarn_throttle",
            "loginfo_throttle",
        ]:
            self.stack.enter_context(patch.object(rospy, name))
        self.stack.enter_context(patch.object(rospy, "is_shutdown", return_value=False))
        self.stack.enter_context(
            patch.object(rospy, "get_time", side_effect=lambda: self.clock.now)
        )
        self.stack.enter_context(
            patch(
                "gimbalrotor.accuracy_recovery.time.sleep", side_effect=self.clock.sleep
            )
        )
        self.stack.enter_context(
            patch(
                "gimbalrotor.accuracy_recovery.time.monotonic",
                side_effect=lambda: self.clock.wall,
            )
        )
        self.addCleanup(self.stack.close)
        self.params = yaml.safe_load(
            (PACKAGE / "config/quad_with_dual_arm/hand_accuracy_test.yaml").read_text()
        )
        self.params.update(
            yaml.safe_load(
                (PACKAGE / "config/quad_with_dual_arm/hanging_teleop.yaml").read_text()
            )
        )

    def player(self):
        target = dict(
            cog=np.zeros(3),
            cog_vel=np.zeros(3),
            rot=self.robot.rot.copy(),
            joints=np.zeros(2),
        )
        targets = SimpleNamespace(
            servo_names=list(self.robot.joints),
            still=lambda t: target,
            first_contact=0,
            time_of=lambda _: 17.0,
        )
        joints = SimpleNamespace(fresh=lambda *a: self.robot.joints.copy())
        return RecoveryTrajectoryPlayer(self.robot, targets, joints, self.params)

    def test_startup_waits_out_a_three_second_old_odometry_sample(self):
        follower = HangingFollower.__new__(HangingFollower)
        follower.robot = self.robot
        follower.contact_feedback = None
        follower.measured_configuration = Mock(
            side_effect=[RuntimeError("age 3.015 s"), np.arange(7)]
        )
        np.testing.assert_equal(follower.wait_for_feedback(), np.arange(7))
        self.assertEqual(follower.measured_configuration.call_count, 2)

    def test_startup_waits_for_qp_feedback_too(self):
        follower = HangingFollower.__new__(HangingFollower)
        follower.robot, follower.p = self.robot, self.params
        follower.ik = SimpleNamespace(joint_names=[])
        follower.measured_configuration = Mock(return_value=np.arange(7))
        follower.contact_feedback = SimpleNamespace(
            get=Mock(side_effect=[RuntimeError("stale QP"), None])
        )
        follower.wait_for_feedback()
        self.assertEqual(follower.contact_feedback.get.call_count, 2)

    def test_persistently_bad_startup_feedback_can_handoff_to_unhook(self):
        follower = HangingFollower.__new__(HangingFollower)
        follower.robot = self.robot
        follower.contact_feedback = None
        follower.measured_configuration = Mock(
            side_effect=RuntimeError("stale odometry")
        )
        with self.assertRaisesRegex(RuntimeError, "did not recover"):
            follower.wait_for_feedback(timeout=0.04)
        self.assertGreaterEqual(self.clock.wall, 0.04)

    def test_paused_playback_does_not_skip_ahead_after_feedback_recovers(self):
        player = self.player()
        player.last_target = player.targets.still(0)
        self.clock.on_sleep = lambda: setattr(
            self.robot, "age", 0.5 if 0.04 < self.clock.wall < 0.20 else 0.0
        )
        progress = []

        def target(t):
            progress.append(t)
            return dict(
                player.targets.still(0),
                cog=np.array([t, 0.0, 0.0]),
                cog_vel=np.array([1.0, 0.0, 0.0]),
            )

        self.assertTrue(player.run(target, 0.12))
        self.assertGreater(self.clock.wall, 0.25)
        self.assertLessEqual(max(np.diff(progress)), 0.04 + 1e-9)
        held = [vel for now, _, vel in self.robot.commands if 10.06 < now < 10.18]
        self.assertTrue(held)
        self.assertTrue(all(np.all(v == 0) for v in held))

    def test_return_commands_respect_support_work_body_and_rotation_rates(self):
        player = self.player()
        player.last_target = player.targets.still(0)
        goal = dict(
            player.last_target,
            cog=np.array([0.5, 0.0, 0.0]),
            joints=np.array([1.0, 2.0]),
            rot=np.array([0.0, np.sin(0.2), 0.0, np.cos(0.2)]),
        )
        command, reached = player._toward_plan(goal, 0.02)
        self.assertFalse(reached)
        self.assertLessEqual(
            abs(command["joints"][0]), self.params["support_joint_speed"] * 0.02 + 1e-12
        )
        self.assertLessEqual(
            abs(command["joints"][1]), self.params["joint_speed"] * 0.02 + 1e-12
        )
        self.assertLessEqual(
            np.linalg.norm(command["cog"]), self.params["root_speed"] * 0.02 + 1e-12
        )

    def test_convergence_recovers_if_feedback_expires_after_sending(self):
        player = self.player()
        player.last_target = player.targets.still(0)
        states = [
            self.robot.joints.copy(),
            RuntimeError("stale between checks"),
            self.robot.joints.copy(),
        ]
        original = player.feedback

        def feedback():
            if states:
                value = states.pop(0)
                if isinstance(value, Exception):
                    raise value
                return value
            return original()

        player.feedback = feedback
        self.assertTrue(player.converge(0, 0.05, 0.05, 0.05, 1.0))

    def test_operator_leaving_hover_stops_playback(self):
        player = self.player()
        self.clock.on_sleep = lambda: setattr(self.robot, "state", 0)
        self.assertFalse(player.hold(0, 5.0))
        self.assertEqual(len(self.robot.commands), 1)

    def test_paused_ros_clock_does_not_advance_the_return_ramp(self):
        player = self.player()
        original = player.targets.still(0)
        player.last_target = original
        player.targets.still = lambda _: dict(original, cog=np.array([1.0, 0.0, 0.0]))
        self.clock.on_sleep = lambda: setattr(self.clock, "now", 10.0)
        self.assertFalse(player.converge(0, 0.05, 0.05, 0.05, 0.06))
        self.assertTrue(all(np.all(cog == 0) for _, cog, _ in self.robot.commands))

    def test_unhook_retries_convergence_and_contact_service_until_success(self):
        calls = []
        convergence = iter([False, False, True, True])
        service = iter([False, True])
        player = SimpleNamespace(
            converge=lambda *a: calls.append("converge") or next(convergence),
            wait_ready=lambda: True,
            hold_last=lambda: calls.append("hold_last"),
            hold=lambda *a: calls.append("ramp_hold") or True,
            play_back=lambda *a: calls.append("play_back") or True,
            send=lambda *a: calls.append("final_hold") or True,
        )

        def off(*a):
            calls.append("contact_off")
            return next(service)

        targets = SimpleNamespace(
            first_contact=0, time_of=lambda _: 17.0, still=lambda _: {}
        )
        with patch.object(node, "switch_contact", side_effect=off), patch.object(
            rospy, "get_param", return_value=5.0
        ):
            self.assertTrue(
                node.unhook(self.params, self.robot, player, targets, 17.0, True)
            )
        self.assertEqual(
            calls,
            [
                "converge",
                "converge",
                "converge",
                "contact_off",
                "hold_last",
                "converge",
                "contact_off",
                "ramp_hold",
                "play_back",
                "final_hold",
            ],
        )

    def test_complete_unhook_pauses_during_load_transfer_and_then_finishes(self):
        player = self.player()
        samples = []

        def at(t):
            samples.append(self.clock.wall)
            return dict(
                cog=np.array([(17.0 - t) * 0.001, 0.0, 0.0]),
                cog_vel=np.array([-0.001, 0.0, 0.0]),
                rot=self.robot.rot.copy(),
                joints=np.zeros(2),
            )

        player.targets.at = at
        player.targets.still = lambda t: dict(at(t), cog_vel=np.zeros(3))
        p = dict(
            self.params, unhook_wait=0.04, approach_window=0.1, approach_speed_scale=1.0
        )
        self.clock.on_sleep = lambda: setattr(
            self.robot, "age", 0.5 if 0.04 < self.clock.wall < 0.14 else 0.0
        )
        off = Mock(return_value=True)
        with patch.object(node, "switch_contact", off), patch.object(
            rospy, "get_param", return_value=0.04
        ):
            self.assertTrue(
                node.unhook(p, self.robot, player, player.targets, 17.0, True)
            )
        off.assert_called_once_with("/gimbalrotor", "hook_bar", False)
        self.assertGreaterEqual(self.clock.wall, 0.25)
        np.testing.assert_allclose(self.robot.cog, [0.0001, 0.0, 0.0], atol=1e-12)

    def test_failed_service_response_is_not_treated_as_contact_off(self):
        response = SimpleNamespace(success=False, message="rejected")
        with patch.object(rospy, "wait_for_service"), patch.object(
            rospy, "ServiceProxy", return_value=lambda _: response
        ):
            self.assertFalse(switch_contact("/robot", "hook", False))

    def test_measurement_and_initialization_exceptions_still_call_unhook(self):
        for failure_at in ["initialization", "measurement"]:
            with self.subTest(failure_at=failure_at), ExitStack() as mocks:
                p = dict(self.params, contact_wait=0.0)
                mocks.enter_context(
                    patch.object(node, "load_params", side_effect=[p, {}])
                )
                mocks.enter_context(patch.object(rospy, "init_node"))
                mocks.enter_context(patch.object(rospy, "Publisher"))
                mocks.enter_context(
                    patch.object(rospy, "get_namespace", return_value="/gimbalrotor/")
                )
                mocks.enter_context(patch.object(rospy, "get_param", return_value=0.0))
                mocks.enter_context(patch.object(rospy, "sleep"))
                mocks.enter_context(
                    patch.object(node, "GimbalrotorInterface", return_value=self.robot)
                )
                mocks.enter_context(patch.object(node, "Latest"))
                mocks.enter_context(patch.object(node, "JointStates"))
                mocks.enter_context(
                    patch.object(
                        node,
                        "Targets",
                        return_value=SimpleNamespace(time_of=lambda _: 17.0),
                    )
                )
                mocks.enter_context(
                    patch.object(
                        node,
                        "json",
                        load=lambda _: dict(frames=[dict(contacts={"hook": []})]),
                    )
                )
                mocks.enter_context(
                    patch.object(node, "switch_contact", return_value=True)
                )
                mocks.enter_context(patch.object(node, "RecoveryTrajectoryPlayer"))
                mocks.enter_context(
                    patch.object(
                        node,
                        "HangingFollower",
                        side_effect=(
                            RuntimeError("init")
                            if failure_at == "initialization"
                            else None
                        ),
                    )
                )
                mocks.enter_context(
                    patch.object(
                        node, "run_accuracy", side_effect=OSError("CSV write failed")
                    )
                )
                unhook = mocks.enter_context(
                    patch.object(node, "unhook", return_value=True)
                )
                node.main()
                unhook.assert_called_once()

    def test_unconverged_targets_and_bad_measurement_row_do_not_stop_sequence(self):
        p = dict(
            self.params,
            targets=[[0.1, 0.1], [0.2, 0.2]],
            repetitions=1,
            return_to_start=False,
            move_timeout=0.04,
            settle_time=0.02,
            measure_time=0.04,
        )
        ik = SimpleNamespace(
            from_plane=lambda v: np.r_[v[0], 0.0, v[1]],
            to_plane=lambda v: np.array([v[0], v[2]]),
            yaw=0.0,
            hook_target=np.zeros(2),
            joint_names=[],
            template=np.zeros(7),
            origin=np.zeros(3),
        )
        follower = SimpleNamespace(
            ik=ik,
            f=SimpleNamespace(tip=np.zeros(2), tip_angle=0.0),
            feedback=dict(tip=np.zeros(2), tip_angle=0.0),
            reached=lambda *a: False,
            step=Mock(return_value=True),
        )
        thrust = SimpleNamespace(
            get=lambda: SimpleNamespace(base_thrust=[1.0, 1.0, 1.0, 1.0])
        )
        indices = []

        def row(*args):
            indices.append(args[2])
            if len(indices) == 1:
                raise RuntimeError("encoder expired after IK")
            values = dict.fromkeys(node.columns(4, []), np.nan)
            values.update(t=args[0], rep=args[1], index=args[2], phase=args[3])
            return list(values.values())

        with tempfile.TemporaryDirectory() as directory:
            p["output_dir"] = directory
            timer = SimpleNamespace(sleep=lambda: self.clock.sleep(0.02))
            with patch.object(rospy, "Rate", return_value=timer), patch.object(
                rospy.Time,
                "now",
                side_effect=lambda: rospy.Time.from_sec(self.clock.now),
            ), patch.object(node, "row", side_effect=row), patch.object(rospy, "Publisher") as publisher:
                node.run_accuracy(
                    p,
                    self.robot,
                    follower,
                    thrust,
                    None,
                    None,
                    Mock(),
                    "perching",
                    True,
                    0,
                )
                messages = [json.loads(call.args[0].data)
                            for call in publisher.return_value.publish.call_args_list]
                samples = [message for message in messages if "phase" in message]
                self.assertTrue(any(message["phase"] == "measure" for message in samples))
                self.assertTrue(all(message["meas_x"] is None for message in samples))
                self.assertEqual(list(Path(directory).iterdir()), [])
        self.assertIn(0, indices)
        self.assertIn(1, indices)
        self.assertLess(self.clock.wall, 1.0)


if __name__ == "__main__":
    unittest.main()
