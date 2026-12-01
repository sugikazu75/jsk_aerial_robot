"""The control loop of the hanging whole-body IK (hanging_ik.py) shared by hanging_teleop.py and
hand_accuracy_test.py: the IK is started at the posture of the robot, and each cycle the target it
follows moves toward the requested one (speed and lag limited), one IK step is solved and its result
is sent to the robot (the CoG and the body attitude to the navigation, the arm joints to the servos).

The IK always keeps the conditions of the hanging (the hook point fixed where it was at the start, the
angle of the hook, the optional CoM task), whether the hook contact of the whole-body controller is on
or not: switch_contact() switches it.
"""

import dataclasses
import math
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
from std_srvs.srv import SetBool

from gimbalrotor.hanging_ik import HangingIK, HangingIKConfig

IK_KEYS = {f.name for f in dataclasses.fields(HangingIKConfig)} - {"front_joints", "rear_joints"}
FOLLOWER_KEYS = IK_KEYS | {
    "joint_group",
    "rate",
    "track_direction",
    "tip_speed",
    "tip_rotation_speed",
    "tip_lag",
    "tip_angle_lag",
    "root_speed",
    "root_rotation_speed",
    "joint_speed",
    "support_joint_speed",
    "feedback_timeout",
    "feedback_time_constant",
    "ik_iterations",
}


def feedback_is_fresh(msg, now, timeout):
    """Accept small /clock delivery skew, while rejecting old or far-future sensor data.

    /clock and controller messages use independent ROS connections. A freshly received force can
    therefore be stamped a few milliseconds ahead of this node's last /clock update. This is not
    a missing/stale QP sample. Keep the tolerance separate from the stale-data timeout.
    """
    if msg is None:
        return False
    age = now - msg.header.stamp.to_sec()
    return math.isfinite(age) and -min(0.02, timeout) <= age <= timeout


def toward(current, goal, step):
    """current moved toward goal by at most step (norm)."""
    delta = np.asarray(goal, float) - current
    norm = np.linalg.norm(delta)
    return current + (delta if norm <= step else delta * step / norm)


def working_hand_prediction(ik, measured_configuration, command):
    """Predict the commanded working arm relative to the *measured* body pose.

    The position servos already close the encoder loop. Treating their unfinished response as a
    model bias and adding it to the previous command creates a second, integral-like servo loop.
    Use commanded work-joint angles for IK prediction; actual encoders remain the basis of torque
    feedback and convergence/evaluation. Support-arm angles do not enter this hand's kinematic chain.
    """
    predicted = measured_configuration.copy()
    predicted[ik.idx_q[3:]] = command[6:9]
    return ik.measure(predicted)


class HandFeedbackCorrection:
    """Smooth the measured-body correction of the commanded working-arm FK.

    Input FK combines the actual body pose with the commanded working-arm angles. The offset
    from nominal whole-body FK therefore reflects body tracking/model error, not unfinished work
    servo motion. The actual encoders are used separately for settling checks and torque feedback.
    tau=0 disables this optional body-pose smoothing. Torque/saturation data pass through unchanged.
    """

    def __init__(self, time_constant):
        if not math.isfinite(time_constant) or time_constant < 0:
            raise ValueError("feedback_time_constant must be finite and nonnegative")
        self.time_constant = time_constant
        self.tip_offset = np.zeros(2)
        self.angle_offset = 0.0

    def update(self, nominal, measured, dt):
        if dt <= 0:
            raise ValueError("feedback update interval must be positive")
        alpha = 1.0 if self.time_constant == 0 else -math.expm1(-dt / self.time_constant)
        self.tip_offset += alpha * (np.asarray(measured["tip"]) - nominal.tip - self.tip_offset)
        raw_angle = math.remainder(measured["tip_angle"] - nominal.tip_angle, 2 * math.pi)
        self.angle_offset += alpha * math.remainder(raw_angle - self.angle_offset, 2 * math.pi)
        self.angle_offset = math.remainder(self.angle_offset, 2 * math.pi)
        return dict(measured, tip=nominal.tip + self.tip_offset,
                    tip_angle=nominal.tip_angle + self.angle_offset)


class JointStates:
    """The latest angle of each joint on <ns>/joint_states (merged by name: several publishers)."""

    def __init__(self, robot_ns):
        self.lock = threading.Lock()
        self.angles = {}
        self.stamps = {}
        rospy.Subscriber(robot_ns + "/joint_states", JointState, self._callback, queue_size=10)

    def _callback(self, msg):
        with self.lock:
            self.angles.update(zip(msg.name, msg.position))
            self.stamps.update({name: rospy.get_time() for name in msg.name})

    def get(self):
        with self.lock:
            return dict(self.angles)

    def fresh(self, names, timeout):
        with self.lock:
            now = rospy.get_time()
            if any(name not in self.angles or now - self.stamps.get(name, -math.inf) > timeout for name in names):
                raise RuntimeError("joint-state feedback is missing or stale")
            return dict(self.angles)

    def wait(self, names, timeout=5.0):
        deadline = rospy.get_time() + timeout
        while not rospy.is_shutdown() and not set(names) <= set(self.get()):
            if rospy.get_time() > deadline:
                raise RuntimeError("no joint states of %s" % sorted(set(names) - set(self.get())))
            rospy.sleep(0.05)
        return self.get()


def switch_contact(robot_ns, name, on):
    """Switch the contact of the whole-body controller on or off; False if it cannot."""
    service = "%s/whole_body/contacts/%s/activate" % (robot_ns, name)
    try:
        rospy.wait_for_service(service, timeout=1.0)
        response = rospy.ServiceProxy(service, SetBool)(on)
        rospy.loginfo("contact %s: %s", name, response.message)
        return bool(response.success)
    except (rospy.ROSException, rospy.ServiceException) as e:
        rospy.logwarn(
            "cannot switch the contact %s %s (%s): is the whole-body controller running " "(bringup whole_body:=true)?",
            name,
            "on" if on else "off",
            e,
        )
        return False


def frame_configuration(ik, data, index):
    """The configuration (pinocchio q of the IK model) of frame index of a trajectory file (its root pose
    and joints)."""
    frame = data["frames"][index]
    q = ik.configuration(np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]), dict(zip(data["joint_names"], frame["joints"])))
    q[:7] = frame["root"]
    return q


class ContactFeedback:
    """Latest QP forces and torques; no hand mocap or raw servo-load-to-Nm conversion."""

    def __init__(self, robot_ns, contact):
        self.lock = threading.Lock()
        self.force = self.torque = None
        rospy.Subscriber(f"{robot_ns}/whole_body/contacts/{contact}/force", WrenchStamped, self._force, queue_size=1)
        rospy.Subscriber(robot_ns + "/whole_body/joint_torque", JointState, self._torque, queue_size=1)

    def _force(self, msg):
        with self.lock:
            self.force = msg

    def _torque(self, msg):
        with self.lock:
            self.torque = msg

    def get(self, names, timeout):
        with self.lock:
            force, torque = self.force, self.torque
        now = rospy.get_time()
        if not all(feedback_is_fresh(msg, now, timeout) for msg in [force, torque]):
            ages = [None if msg is None else round(now - msg.header.stamp.to_sec(), 6)
                    for msg in [force, torque]]
            raise RuntimeError(
                f"whole-body QP feedback is missing or stale (force/torque age {ages} s, "
                f"timeout {timeout} s); holding the last command")
        values = dict(zip(torque.name, zip(torque.effort, torque.position)))
        if any(name not in values for name in names):
            raise RuntimeError("whole-body QP does not report the support joints and their limits")
        f = force.wrench.force
        tau, limits = np.array([values[name] for name in names], float).T
        local_force = np.array([f.x, f.y, f.z])
        if not np.all(np.isfinite(np.r_[local_force, tau, limits])) or np.any(limits <= 0):
            raise RuntimeError("invalid whole-body QP contact feedback")
        return local_force, tau, limits


class HangingFollower:
    def __init__(self, robot, p, start=None):
        """Wait for the hover and the state of the robot, and start the IK: at start, a function of the
        IK returning a configuration (e.g. a frame of the plan: the hook point on the bar where it was
        planned), or at the posture of the robot now (None). The hook point, the plane and the starting
        posture of the IK are those of that configuration."""
        self.robot, self.p = robot, p
        rospy.loginfo("waiting for the hover state and the odometry")
        if not robot.waitForState(robot.HOVER_STATE):
            raise rospy.ROSInterruptException("shutdown")
        while not rospy.is_shutdown() and robot.getBaseOdom() is None:
            rospy.sleep(0.1)
        config = HangingIKConfig(**{k: (tuple(p[k]) if isinstance(p[k], list) else p[k]) for k in IK_KEYS})
        self.ik = HangingIK(rospy.get_param("robot_description"), config)
        self.joints = JointStates(robot.robot_ns)
        # activate_hook only decides whether teleop switches the contact; it may already be on.
        self.contact_enabled = bool(p.get("contact", True))
        contact = p.get("hook_contact", "hook_bar")
        contact_config = rospy.get_param(f"{robot.robot_ns}/controller/whole_body/contacts/{contact}", {})
        if self.contact_enabled and (
            contact_config.get("link") != config.hook_link
            or not np.allclose(contact_config.get("xyz", [math.nan] * 3), config.hook_offset)
        ):
            raise RuntimeError("IK and controller must use the same hook link and contact offset")
        self.contact_quaternion = contact_config.get("quaternion", [1.0, 0.0, 0.0, 0.0])
        self.contact_feedback = ContactFeedback(robot.robot_ns, contact) if self.contact_enabled else None
        # Model/collision setup can hold the GIL long enough that the cached
        # odometry becomes stale. Yield to callbacks and initialize only from
        # fresh samples, instead of terminating after that one startup race.
        measured = self.wait_for_feedback()
        q = (
            start(self.ik)
            if start is not None
            else measured
        )
        self.x = self.ik.start(q)
        self.f = self.ik.features(self.x)
        self.result = None
        self.dt = 1.0 / float(p["rate"])
        self.step_bound = (
            np.array(
                [p["root_speed"]] * 2
                + [p["root_rotation_speed"]]
                + [p["support_joint_speed"]] * 3
                + [p["joint_speed"]] * 3,
                float,
            )
            * self.dt
        )
        self.tip, self.angle = self.f.tip.copy(), self.f.tip_angle  # what the IK follows
        self.last_step = np.zeros_like(self.x)
        self.cog_prev = None
        self.cog = self.rot = self.joint_targets = None  # the last targets sent
        self.feedback = self.ik.measure(self.wait_for_feedback())
        self.hand_feedback = HandFeedbackCorrection(float(p["feedback_time_constant"]))

    def wait_for_feedback(self, timeout=5.0):
        """Wait for fresh startup data without moving or requiring /clock to run."""
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown():
            if self.robot.getFlightState() != self.robot.HOVER_STATE:
                raise rospy.ROSInterruptException("left hover while waiting for IK feedback")
            try:
                q = self.measured_configuration()
                if self.contact_feedback is not None:
                    self.contact_feedback.get(self.ik.joint_names, self.p["feedback_timeout"])
                return q
            except RuntimeError as error:
                rospy.logwarn_throttle(2.0, "waiting for fresh IK startup feedback: %s" % error)
                if time.monotonic() >= deadline:
                    raise RuntimeError("fresh IK startup feedback did not recover: %s" % error) from error
                time.sleep(0.02)
        raise rospy.ROSInterruptException("shutdown while waiting for IK feedback")

    def hold_hand(self):
        """The target the IK follows: where the hand of the IK is now."""
        self.feedback = self.measure()
        self.tip, self.angle = self.feedback["tip"].copy(), self.feedback["tip_angle"]

    def reached(self, goal, goal_angle, tolerance=1e-4, angle_tolerance=1e-3):
        """The target the IK follows is at the requested one (not that the hand is there)."""
        angle_ok = (not self.p["track_direction"]) or abs(
            math.remainder(goal_angle - self.angle, 2 * math.pi)
        ) < angle_tolerance
        return np.linalg.norm(np.asarray(goal) - self.tip) < tolerance and angle_ok

    def step(self, goal, goal_angle):
        """One cycle toward the requested hand (u, z) and angle: the IK and the targets sent. False if the
        robot is not hovering any more."""
        p, dt = self.p, self.dt
        try:
            q = self.measured_configuration()
            feedback = self.ik.measure(q)
            if self.contact_feedback is not None:
                local, tau, limits = self.contact_feedback.get(self.ik.joint_names, p["feedback_timeout"])
                feedback.update(
                    support_force_world=self.ik.contact_force_world(q, local, self.contact_quaternion),
                    joint_torque=tau,
                    joint_limits=limits,
                )
        except RuntimeError as error:
            rospy.logerr("IK stopped: %s", error)
            return False
        self.feedback = feedback
        measured_tip, measured_angle = feedback["tip"], feedback["tip_angle"]
        # within the lag of the hand, then toward the goal
        if np.linalg.norm(self.tip - measured_tip) > p["tip_lag"]:
            self.tip = toward(measured_tip, self.tip, p["tip_lag"])
        self.tip = toward(self.tip, goal, p["tip_speed"] * dt)
        lag = math.remainder(self.angle - measured_angle, 2 * math.pi)
        self.angle = measured_angle + max(-p["tip_angle_lag"], min(p["tip_angle_lag"], lag))
        turn = math.remainder(goal_angle - self.angle, 2 * math.pi)
        self.angle += max(-p["tip_rotation_speed"] * dt, min(p["tip_rotation_speed"] * dt, turn))

        prediction = working_hand_prediction(self.ik, q, self.x)
        # Correct only for the actual body pose, not for the work servos' pending joint motion.
        task_feedback = dict(feedback, tip=prediction["tip"], tip_angle=prediction["tip_angle"])
        corrected_feedback = self.hand_feedback.update(self.ik.features(self.x), task_feedback, dt)
        result = self.ik.solve(
            self.x,
            self.tip,
            self.angle if p["track_direction"] else None,
            self.step_bound,
            int(p["ik_iterations"]),
            feedback=corrected_feedback,
            previous_step=self.last_step,
        )
        self.last_step = result.p - self.x
        self.result, self.x, self.f = result, result.p, result.features
        cog, rot, joints = self.ik.targets(self.x)
        vel = np.zeros(3) if self.cog_prev is None else (cog - self.cog_prev) / dt
        self.cog_prev = cog
        if not self.robot.sendCogTarget(cog, vel, rot):
            rospy.logerr("not hovering any more (state %s): stopped", self.robot.getFlightState())
            return False
        self.robot.sendJointTarget(self.ik.joint_names, joints)
        self.cog, self.rot, self.joint_targets = cog, rot, joints

        if result.hook_soft:
            rospy.logwarn_throttle(1.0, "the hook cannot be kept exactly (%.1f mm off)" % (1e3 * result.hook_error))
        if result.torque_blocked:
            rospy.logwarn_throttle(1.0, "IK step reduced by joint torque limits")
        if result.blocked:
            rospy.logwarn_throttle(1.0, "stopped by a self-collision of %s" % result.blocked)
        if np.linalg.norm(self.tip - measured_tip) > 0.9 * p["tip_lag"]:  # the hand does not follow
            rospy.loginfo_throttle(
                2.0, "hand following lag %.1f mm; requested-goal error %.1f mm (reference speed limited)",
                1e3 * np.linalg.norm(self.tip - measured_tip),
                1e3 * np.linalg.norm(np.asarray(goal) - measured_tip))
        return True

    def measured_configuration(self):
        """Snapshot of estimated body pose and fresh encoder angles; no hand mocap input."""
        odom = self.robot.getBaseOdom()
        timeout = self.p["feedback_timeout"]
        now = rospy.get_time()
        if not feedback_is_fresh(odom, now, timeout):
            age = None if odom is None else now - odom.header.stamp.to_sec()
            raise RuntimeError(f"body odometry is missing or stale (age {age} s, timeout {timeout} s)")
        position, rotation = odom.pose.pose.position, odom.pose.pose.orientation
        joints = self.joints.fresh(self.ik.joint_names, timeout)
        return self.ik.configuration(
            [position.x, position.y, position.z], [rotation.x, rotation.y, rotation.z, rotation.w], joints
        )

    def measure(self):
        """The hand, the hook, the CoM and the pitch of the robot as estimated (the baselink odometry and
        the joint states), in the plane of the IK (HangingIK.measure)."""
        q = self.measured_configuration()
        return self.ik.measure(q)
