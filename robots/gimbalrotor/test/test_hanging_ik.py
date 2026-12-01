#!/usr/bin/env python3
"""Offline regression checks for measured-state hand IK and loaded-joint constraints.

Run after sourcing the ROS workspace: python3 -m unittest discover -s test -p test_hanging_ik.py
No ROS master, hardware or hand motion-capture input is needed.
"""
import math
import importlib.util
from pathlib import Path
import subprocess
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pinocchio as pin
import rospkg
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import rospy

from gimbalrotor.hanging_ik import HangingIK, HangingIKConfig, wrap
from gimbalrotor.hanging_follower import ContactFeedback, HangingFollower, HandFeedbackCorrection, feedback_is_fresh, working_hand_prediction


class TestHangingIK(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package = Path(rospkg.RosPack().get_path("gimbalrotor"))
        cls.urdf = subprocess.check_output(
            ["xacro", str(package / "robots/quad_with_dual_arm/gimbalrotor.urdf.xacro")], text=True
        )

    def start(self, **kwargs):
        ik = HangingIK(self.urdf, HangingIKConfig(check_collision=False, **kwargs))
        angles = dict(zip(ik.joint_names, [-0.79, -0.99, -1.33, 0.0, 1.2, -1.2]))
        quaternion = pin.Quaternion(pin.rpy.rpyToMatrix(0.04, 0.02, math.pi - 0.03)).coeffs()
        q = ik.configuration([-0.02, 0.01, 0.72], quaternion, angles)
        return ik, ik.start(q), q

    @staticmethod
    def step_bound():
        return 0.02 * np.array([0.05, 0.05, 0.2] + [0.03] * 3 + [0.4] * 3)

    def test_initial_geometry_keeps_measured_roll(self):
        ik, x, q = self.start()
        np.testing.assert_allclose(ik.q(x), q, atol=1e-12)
        np.testing.assert_allclose(ik.features(x).tip, ik.measure(q)["tip"], atol=1e-12)

    def test_hold_does_not_recenter_body_or_support_arm(self):
        ik, x, q = self.start()
        m = ik.measure(q)
        result = ik.solve(x, m["tip"], m["tip_angle"], self.step_bound(), feedback=m)
        np.testing.assert_allclose(result.p, x, atol=1e-8)
        self.assertLess(result.hook_error, 1e-8)

    def test_contact_torque_includes_force_lever_arm(self):
        ik, x, q = self.start()
        force = np.array([1.7, 0.1, 8.4])
        ik.support_force_world = force
        computed = ik.features(x).support_torque
        gravity = pin.computeGeneralizedGravity(ik.model, ik.data, q).copy()[ik.front_v]
        derivatives = []
        for index in ik.idx_q[:3]:
            points = []
            for sign in [-1, 1]:
                moved = q.copy()
                moved[index] += sign * 1e-6
                pin.framesForwardKinematics(ik.model, ik.data, moved)
                points.append(ik.data.oMf[ik.hook_frame].act(ik.hook_offset).copy())
            derivatives.append((points[1] - points[0]) / 2e-6)
        expected = gravity - np.asarray(derivatives) @ force
        np.testing.assert_allclose(computed, expected, atol=2e-8)

    def test_support_moves_slowly_and_contact_point_is_kept(self):
        ik, x, _ = self.start()
        initial = x.copy()
        f = ik.features(x)
        goal = f.tip + [0.015, -0.015]
        angle = f.tip_angle
        bound = self.step_bound()
        largest = np.zeros(9)
        for _ in range(100):
            previous = x.copy()
            result = ik.solve(x, goal, angle, bound)
            x = result.p
            largest = np.maximum(largest, np.abs(x - previous))
            self.assertLess(result.hook_error, 2e-6)
        self.assertLess(np.linalg.norm(ik.features(x).tip - goal), 5e-4)
        self.assertTrue(np.all(largest <= bound + 1e-7))
        self.assertGreater(np.linalg.norm(x[6:] - initial[6:]), 5 * np.linalg.norm(x[3:6] - initial[3:6]))

    def test_saturated_positive_and_negative_torques_cannot_grow(self):
        for sign in [-1, 1]:
            for delta in [[0.02, 0.02], [-0.02, -0.02], [0.02, -0.02], [-0.02, 0.02]]:
                with self.subTest(sign=sign, delta=delta):
                    ik, x, _ = self.start()
                    force = np.array([1.7, 0.0, 8.4])
                    ik.support_force_world = force
                    f0 = ik.features(x)
                    model0 = np.r_[f0.support_torque, f0.torque]
                    limits = np.r_[ik.front_effort, ik.effort]
                    # Include a saturated work joint too, not just the supporting arm.
                    tau0 = sign * 0.98 * limits
                    result = ik.solve(
                        x,
                        f0.tip + delta,
                        f0.tip_angle,
                        self.step_bound(),
                        feedback={"support_force_world": force, "joint_torque": tau0, "joint_limits": limits},
                    )
                    f1 = result.features
                    predicted = tau0 + np.r_[f1.support_torque, f1.torque] - model0
                    self.assertTrue(np.all(sign * (predicted - tau0) <= 1.01e-6))
                    self.assertTrue(np.all(np.abs(predicted) <= limits + 1e-6))

    def test_smaller_live_limits_are_respected(self):
        ik, x, _ = self.start()
        f0 = ik.features(x)
        limits = np.array([0.8, 1.0, 1.0, 1.1, 1.0, 1.0])
        tau0 = 0.98 * limits
        result = ik.solve(
            x,
            f0.tip + [0.02, -0.02],
            f0.tip_angle,
            self.step_bound(),
            feedback={"joint_torque": tau0, "joint_limits": limits},
        )
        predicted = (
            tau0 + np.r_[result.features.support_torque, result.features.torque] - np.r_[f0.support_torque, f0.torque]
        )
        self.assertTrue(np.all(predicted <= tau0 + 1.01e-6))

    def test_measured_hand_feedback_compensates_tracking_bias(self):
        errors = []
        for feedback_enabled in [False, True]:
            ik, x, _ = self.start()
            nominal = ik.features(x)
            goal = nominal.tip + [0.01, -0.01]
            angle = nominal.tip_angle
            for _ in range(180):
                q = ik.q(x)
                q[0] += 0.012
                q[2] -= 0.015
                q[ik.idx_q[3]] += 0.015
                measurement = ik.measure(q)
                result = ik.solve(x, goal, angle, self.step_bound(), feedback=measurement if feedback_enabled else None)
                x = result.p
            q = ik.q(x)
            q[0] += 0.012
            q[2] -= 0.015
            q[ik.idx_q[3]] += 0.015
            errors.append(np.linalg.norm(ik.measure(q)["tip"] - goal))
        self.assertGreater(errors[0], 0.01)
        self.assertLess(errors[1], 0.001)

    def test_qp_feedback_rejects_stale_messages_and_missing_limits(self):
        reader = ContactFeedback.__new__(ContactFeedback)
        reader.lock = threading.Lock()
        reader.force = WrenchStamped()
        reader.torque = JointState()
        reader.force.header.stamp = rospy.Time.from_sec(1.0)
        reader.torque.header.stamp = rospy.Time.from_sec(1.0)
        with patch("rospy.get_time", return_value=2.0):
            with self.assertRaisesRegex(RuntimeError, "stale"):
                reader.get(["front_arm_joint1"], 0.25)
        with patch("rospy.get_time", return_value=1.1):
            with self.assertRaisesRegex(RuntimeError, "limits"):
                reader.get(["front_arm_joint1"], 0.25)
        reader.torque.name = ["front_arm_joint1"]
        reader.torque.effort = [-2.1]
        reader.torque.position = [2.15]
        with patch("rospy.get_time", return_value=1.1):
            self.assertAlmostEqual(reader.get(["front_arm_joint1"], 0.25)[1][0], -2.1)

    def test_fresh_qp_sample_can_be_ahead_of_sim_clock(self):
        reader = ContactFeedback.__new__(ContactFeedback)
        reader.lock = threading.Lock()
        reader.force = WrenchStamped()
        reader.torque = JointState()
        reader.torque.name = ['front_arm_joint1']
        reader.torque.effort = [-2.1]
        reader.torque.position = [2.15]
        # Reproduce the failure recorded in the MuJoCo bag: a new QP sample arrives before /clock.
        reader.force.header.stamp = rospy.Time.from_sec(319.653)
        reader.torque.header.stamp = rospy.Time.from_sec(319.653)
        with patch('rospy.get_time', return_value=319.652):
            self.assertAlmostEqual(reader.get(['front_arm_joint1'], .25)[1][0], -2.1)
        # A genuinely old sample or a large future jump must still stop the IK.
        for now in [319.953, 319.553]:
            with patch('rospy.get_time', return_value=now):
                with self.assertRaisesRegex(RuntimeError, 'stale'):
                    reader.get(['front_arm_joint1'], .25)

    def test_commanded_hand_prediction_does_not_reintegrate_servo_lag(self):
        ik, x, q = self.start()
        first = working_hand_prediction(ik, q, x)
        lagged = q.copy()
        lagged[ik.idx_q[3:]] += [.03,-.02,.015]
        self.assertGreater(np.linalg.norm(ik.measure(lagged)['tip']-ik.measure(q)['tip']), .005)
        second = working_hand_prediction(ik, lagged, x)
        np.testing.assert_allclose(first['tip'], second['tip'], atol=1e-12)
        moved = lagged.copy();moved[:3] += .02*ik.heading
        third = working_hand_prediction(ik, moved, x)
        np.testing.assert_allclose(third['tip']-second['tip'], [.02,0.], atol=1e-12)

    def test_reachable_hand_step_keeps_body_and_support_commands_fixed(self):
        ik, x, _ = self.start()
        f = ik.features(x)
        result = ik.solve(x, f.tip+[.001,-.001], f.tip_angle, self.step_bound())
        self.assertTrue(result.work_only)
        np.testing.assert_allclose(result.p[:6], x[:6], atol=1e-10)
        self.assertGreater(np.linalg.norm(result.p[6:]-x[6:]), 1e-5)

    def test_delayed_servos_compensate_body_bias_without_moving_body_reference(self):
        ik, x, actual = self.start()
        initial = x.copy(); f = ik.features(x)
        # A body-position reference change need not be reached: keep a 15/20-mm body bias and
        # require the working arm to compensate it from measured body feedback.
        actual[0] += .015
        actual[2] -= .020
        follower = HangingFollower.__new__(HangingFollower)
        follower.ik=ik;follower.x=x;follower.f=f;follower.tip=f.tip.copy();follower.angle=f.tip_angle
        follower.dt=.02;follower.step_bound=self.step_bound();follower.last_step=np.zeros(9)
        follower.cog_prev=None;follower.contact_feedback=None;follower.hand_feedback=HandFeedbackCorrection(.1)
        follower.p=dict(feedback_timeout=.25,tip_lag=.02,tip_speed=.05,tip_angle_lag=.2,
                        tip_rotation_speed=.3,track_direction=True,ik_iterations=5)
        def odometry():
            pin.framesForwardKinematics(ik.model,ik.data,actual)
            base=ik.data.oMf[ik.baselink];msg=Odometry();msg.header.stamp=rospy.Time.from_sec(1.)
            for k,v in zip('xyz',base.translation):setattr(msg.pose.pose.position,k,v)
            for k,v in zip('xyzw',pin.Quaternion(base.rotation).coeffs()):setattr(msg.pose.pose.orientation,k,v)
            return msg
        commanded=[actual[ik.idx_q].copy()]
        follower.robot=SimpleNamespace(getBaseOdom=odometry,sendCogTarget=lambda *args:True,
                                       sendJointTarget=lambda names,values:commanded.append(np.array(values)))
        follower.joints=SimpleNamespace(fresh=lambda *args:dict(zip(ik.joint_names,actual[ik.idx_q])))
        goal=f.tip+[.01,-.015];angle=f.tip_angle;samples=[]
        history=[actual[ik.idx_q].copy() for _ in range(3)]
        with patch('rospy.get_time',return_value=1.1),patch('rospy.logwarn_throttle'),patch('rospy.loginfo_throttle'):
            for _ in range(300):
                self.assertTrue(follower.step(goal,angle))
                actual[ik.idx_q] += (1-math.exp(-.02/.04))*(history[0]-actual[ik.idx_q])
                history=history[1:]+[commanded[-1]]
                samples.append(ik.measure(actual)['tip'].copy())
        samples=np.array(samples)
        self.assertLess(np.linalg.norm(samples[-1]-goal),.002)
        self.assertLess(np.linalg.norm(samples[-100:].std(0)),.0002)
        np.testing.assert_allclose(follower.x[:6],initial[:6],atol=1e-6)

    def test_hand_convergence_requires_measurement_to_stay_inside_tolerance(self):
        path=Path(__file__).resolve().parents[1]/'scripts/execution/hand_accuracy_test.py'
        spec=importlib.util.spec_from_file_location('accuracy_settling_test',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        check=module.HandSettlingCheck(.005,.03,.5)
        goal=np.array([.6,.5])
        outside=dict(tip=goal+[.01,0.],tip_angle=0.)
        inside=dict(tip=goal+[.001,0.],tip_angle=.01)
        self.assertFalse(check.update(outside,goal,0.,1.,True,True))
        self.assertFalse(check.update(inside,goal,0.,2.,True,True))
        self.assertFalse(check.update(outside,goal,0.,2.3,True,True))
        self.assertFalse(check.update(inside,goal,0.,2.4,True,True))
        self.assertTrue(check.update(inside,goal,0.,3.,True,True))
        self.assertFalse(check.update(inside,goal,0.,3.1,False,True))

    def test_command_smoothing_reduces_a_direction_reversal(self):
        ik, x, _ = self.start()
        f0 = ik.features(x)
        forward = ik.solve(x, f0.tip+[.001,-.001], f0.tip_angle, self.step_bound())
        increment = forward.p-x
        x = forward.p
        reverse_goal = f0.tip+[-.001,.001]
        abrupt = ik.solve(x, reverse_goal, f0.tip_angle, self.step_bound())
        smooth = ik.solve(x, reverse_goal, f0.tip_angle, self.step_bound(), previous_step=increment)
        abrupt_change = np.linalg.norm((abrupt.p-x)-increment)
        smooth_change = np.linalg.norm((smooth.p-x)-increment)
        self.assertLess(smooth_change, abrupt_change)
        self.assertLess(smooth.hook_error, 2e-6)
        self.assertTrue(np.all(abs(smooth.p-x)<=self.step_bound()+1e-7))

    def test_slow_hand_feedback_damps_a_delayed_position_servo(self):
        amplitudes = []
        for time_constant in [0.0, 0.5]:
            correction = HandFeedbackCorrection(time_constant)
            command = actual = 0.0
            history = [0.0] * 3
            samples = []
            for _ in range(1000):
                nominal = SimpleNamespace(tip=np.array([command, 0.0]), tip_angle=0.0)
                # A position servo with a 40-ms time constant and 40-ms observation delay.
                feedback = correction.update(nominal, {'tip':np.array([history[0], 0.0]),
                                                       'tip_angle':0.0}, .02)
                increment = np.clip(.1 - feedback['tip'][0], -.008, .008)
                command += increment
                actual += (1-math.exp(-.02/.04)) * (command-actual)
                history = history[1:] + [actual]
                samples.append(actual)
            amplitudes.append(np.std(samples[-200:]))
            if time_constant:
                self.assertAlmostEqual(actual, .1, places=4)
        self.assertGreater(amplitudes[0], .005)
        self.assertLess(amplitudes[1], amplitudes[0] / 20)

    def test_hand_filter_keeps_torque_feedback_and_handles_angle_wrap(self):
        correction = HandFeedbackCorrection(.5)
        nominal = SimpleNamespace(tip=np.zeros(2), tip_angle=math.pi-.01)
        torque = np.array([-2.14]*6)
        measurement = {'tip':np.array([.02,-.01]), 'tip_angle':-math.pi+.01,
                       'joint_torque':torque}
        for _ in range(250):
            filtered = correction.update(nominal, measurement, .02)
        np.testing.assert_allclose(filtered['tip'], measurement['tip'], atol=1e-6)
        self.assertLess(abs(wrap(filtered['tip_angle']-measurement['tip_angle'])), 1e-6)
        self.assertIs(filtered['joint_torque'], torque)
        np.testing.assert_allclose(measurement['tip'], [.02,-.01])

    def test_unhook_transfers_load_before_replaying_the_approach(self):
        self.check_unhook_service(True)

    def test_unhook_does_not_move_if_contact_deactivation_fails(self):
        self.check_unhook_service(False)

    def check_unhook_service(self, service_ok):
        path = Path(__file__).resolve().parents[1] / 'scripts/execution/hand_accuracy_test.py'
        spec = importlib.util.spec_from_file_location('accuracy_unhook_test', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        calls = []
        state = [5]
        robot = SimpleNamespace(robot_ns='/gimbalrotor', HOVER_STATE=5, getFlightState=lambda:state[0])
        player = SimpleNamespace(
            converge=lambda *args: calls.append('converge') or True,
            wait_ready=lambda:True,
            hold_last=lambda:calls.append('hold_last'),
            hold=lambda t, duration: calls.append(('hold', duration)) or True,
            play_back=lambda *args: calls.append('play_back') or True,
            send=lambda *args: calls.append('send') or True)
        targets = SimpleNamespace(first_contact=0, time_of=lambda _:17., still=lambda _: {})
        params = dict(converge_pos=.05, converge_vel=.05, converge_joint=.05, converge_timeout=15.,
                      hook_contact='hook_bar', unhook_wait=1., approach_window=2., approach_speed_scale=.3)
        def deactivate(*args):
            calls.append('contact_off')
            if not service_ok:
                state[0] = 0  # The operator leaves hover after the failed request.
            return service_ok
        with patch.object(module, 'switch_contact', side_effect=deactivate), \
             patch('rospy.get_param', return_value=5.), patch('rospy.loginfo'), patch('rospy.logerr'), \
             patch('rospy.logwarn'), patch('rospy.is_shutdown',return_value=False), patch.object(module.time,'sleep'):
            result = module.unhook(params, robot, player, targets, 17., True)
        self.assertEqual(result, service_ok)
        if service_ok:
            self.assertEqual(calls, ['converge', 'contact_off', ('hold', 6.), 'play_back', 'send'])
        else:
            self.assertEqual(calls, ['converge', 'contact_off', 'hold_last'])

    def test_body_odometry_allows_small_clock_skew_only(self):
        odom = Odometry()
        odom.header.stamp = rospy.Time.from_sec(319.653)
        self.assertTrue(feedback_is_fresh(odom, 319.652, .25))
        self.assertFalse(feedback_is_fresh(odom, 319.953, .25))
        self.assertFalse(feedback_is_fresh(odom, 319.553, .25))
        self.assertFalse(feedback_is_fresh(None, 319.652, .25))

    def test_follower_uses_live_fk_and_stops_before_sending_stale_data(self):
        ik, x, q = self.start()
        follower = HangingFollower.__new__(HangingFollower)
        f = ik.features(x)
        follower.ik = ik
        follower.x = x
        follower.f = f
        follower.tip = f.tip.copy()
        follower.angle = f.tip_angle
        follower.dt = 0.02
        follower.step_bound = self.step_bound()
        follower.last_step = np.zeros_like(x)
        follower.cog_prev = None
        follower.contact_feedback = None
        follower.hand_feedback = HandFeedbackCorrection(.5)
        follower.p = dict(
            feedback_timeout=0.25,
            tip_lag=0.02,
            tip_speed=0.05,
            tip_angle_lag=0.2,
            tip_rotation_speed=0.3,
            track_direction=True,
            ik_iterations=5,
        )
        # Actual body is lower than the command model; no hand mocap is supplied.
        actual = q.copy()
        actual[2] -= 0.015
        pin.framesForwardKinematics(ik.model, ik.data, actual)
        base = ik.data.oMf[ik.baselink]
        odom = Odometry()
        odom.header.stamp = rospy.Time.from_sec(1.0)
        for key, value in zip("xyz", base.translation):
            setattr(odom.pose.pose.position, key, value)
        for key, value in zip("xyzw", pin.Quaternion(base.rotation).coeffs()):
            setattr(odom.pose.pose.orientation, key, value)
        calls = []
        follower.robot = SimpleNamespace(
            getBaseOdom=lambda: odom,
            sendCogTarget=lambda *args: calls.append(("cog", args)) or True,
            sendJointTarget=lambda *args: calls.append(("joints", args)),
        )
        follower.joints = SimpleNamespace(fresh=lambda *args: dict(zip(ik.joint_names, actual[ik.idx_q])))
        with patch("rospy.get_time", return_value=1.1), patch("rospy.logwarn_throttle"):
            self.assertTrue(follower.step(f.tip, f.tip_angle))
        self.assertGreater(np.linalg.norm(follower.feedback["tip"] - f.tip), 0.01)
        self.assertGreater(np.linalg.norm(follower.x - x), 1e-5)
        self.assertEqual([call[0] for call in calls], ["cog", "joints"])
        calls.clear()
        with patch("rospy.get_time", return_value=2.0), patch("rospy.logerr"):
            self.assertFalse(follower.step(f.tip, f.tip_angle))
        self.assertEqual(calls, [])


if __name__ == "__main__":
    unittest.main()
