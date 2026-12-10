"""Persistent, feedback-gated execution of the accuracy test's exit trajectory."""

import time

import numpy as np
import pinocchio as pin
import rospy

from gimbalrotor.hanging_follower import feedback_is_fresh, switch_contact
from gimbalrotor.trajectory_follower import TrajectoryPlayer


def active(robot):
    """Respect shutdown and the operator switching to landing/disarm."""
    return not rospy.is_shutdown() and robot.getFlightState() == robot.HOVER_STATE


def run_unhook(p, robot, player, targets, t0, contact=True, contact_switch=None):
    """Persistent return, load transfer, and reverse approach, independent of a test."""
    contact_switch = switch_contact if contact_switch is None else contact_switch
    while active(robot):
        if not player.converge(
            t0,
            p["converge_pos"],
            p["converge_vel"],
            p["converge_joint"],
            p["converge_timeout"],
        ):
            rospy.logwarn(
                "unhook pending: plan posture not converged; holding and retrying"
            )
            time.sleep(float(p.get("unhook_retry_interval", 1.0)))
            continue
        if not contact:
            break
        if not player.wait_ready():
            return False
        if contact_switch(robot.robot_ns, p["hook_contact"], False):
            break
        rospy.logwarn(
            "unhook pending: contact deactivation failed; holding and retrying"
        )
        player.hold_last()
        time.sleep(float(p.get("unhook_retry_interval", 1.0)))
    else:
        return False
    if contact:
        ramp = float(
            rospy.get_param(
                "%s/controller/whole_body/contacts/%s/ramp_time"
                % (robot.robot_ns, p["hook_contact"]),
                2.0,
            )
        )
        rospy.loginfo(
            "contact %s off: transferring load to rotors for %.1f s",
            p["hook_contact"],
            ramp + float(p["unhook_wait"]),
        )
        if not player.hold(t0, ramp + float(p["unhook_wait"])):
            return False
    end = max(targets.time_of(targets.first_contact) - float(p["approach_window"]), 0.0)
    if not player.play_back(t0, end, float(p["approach_speed_scale"])):
        return False
    if not player.send(targets.still(end)):
        return False
    rospy.loginfo(
        "unhook complete: holding clear of the bar; move away and land by teleoperation"
    )
    return True


class RecoveryTrajectoryPlayer(TrajectoryPlayer):
    """Pause on stale data, retain progress, and ramp the return to the plan.

    Missing feedback never permits a contact release or new trajectory progress.
    Waiting uses wall time so a paused simulation remains responsive to shutdown.
    """

    def __init__(self, robot, targets, joints, params):
        super().__init__(robot, targets, float(params["rate"]))
        self.joints, self.params = joints, params
        self.last_target = None

    def feedback(self):
        now = rospy.get_time()
        timeout = self.params["feedback_timeout"]
        for name, msg in [
            ("body", self.robot.getBaseOdom()),
            ("CoG", self.robot.getCogOdom()),
        ]:
            if not feedback_is_fresh(msg, now, timeout):
                raise RuntimeError("unhook %s odometry is missing or stale" % name)
        joints = self.joints.fresh(self.targets.servo_names, timeout)
        values = np.r_[
            self.robot.getCogPos(),
            self.robot.getCogLinVel(),
            self.robot.getBaseRot(),
            [joints[name] for name in self.targets.servo_names],
        ]
        if not np.all(np.isfinite(values)):
            raise RuntimeError("unhook pose/joint feedback contains non-finite values")
        return joints

    def hold_last(self):
        if self.last_target is not None and active(self.robot):
            # A pending nonzero feed-forward velocity must not remain active
            # while the trajectory is paused.
            try:
                super().send(dict(self.last_target, cog_vel=np.zeros(3)))
            except (RuntimeError, rospy.ROSException) as error:
                rospy.logwarn_throttle(
                    2.0, "unhook holding command could not be sent: %s" % error
                )

    def ready(self):
        try:
            self.feedback()
            return True
        except RuntimeError as error:
            self.hold_last()
            rospy.logwarn_throttle(
                2.0, "%s; unhook pending, holding the last command" % error
            )
            return False

    def wait_ready(self):
        while active(self.robot):
            if self.ready():
                return True
            time.sleep(1.0 / self.rate)
        return False

    def send(self, target):
        sent = super().send(target)
        if sent:
            self.last_target = {
                key: np.array(value, copy=True) for key, value in target.items()
            }
        return sent

    def inherit_command(self, follower):
        if follower is not None and follower.cog is not None:
            self.last_target = dict(
                cog=follower.cog.copy(),
                cog_vel=np.zeros(3),
                rot=follower.rot.copy(),
                joints=follower.joint_targets.copy(),
            )
            self.hold_last()

    def run(self, target_at, duration):
        elapsed, previous = 0.0, rospy.get_time()
        while active(self.robot):
            now = rospy.get_time()
            dt, previous = min(max(now - previous, 0.0), 2.0 / self.rate), now
            if self.ready():
                next_time = min(elapsed + dt, duration)
                try:
                    if self.send(target_at(next_time)):
                        elapsed = next_time
                        if elapsed >= duration:
                            return True
                except (RuntimeError, rospy.ROSException) as error:
                    self.hold_last()
                    rospy.logwarn_throttle(2.0, "unhook playback pending: %s" % error)
            time.sleep(1.0 / self.rate)
        return False

    def _toward_plan(self, target, dt):
        """Bound the return command, including when a measurement aborted early."""
        if self.last_target is None:
            measured = self.feedback()
            self.last_target = dict(
                cog=np.asarray(self.robot.getCogPos()).copy(),
                cog_vel=np.zeros(3),
                rot=np.asarray(self.robot.getBaseRot()).copy(),
                joints=np.array([measured[n] for n in self.targets.servo_names]),
            )
        previous = self.last_target
        delta = np.asarray(target["cog"]) - previous["cog"]
        joint_delta = np.asarray(target["joints"]) - previous["joints"]
        qa, qb = pin.Quaternion(previous["rot"]), pin.Quaternion(
            np.asarray(target["rot"])
        )
        angle = 2.0 * np.arccos(np.clip(abs(qa.coeffs() @ qb.coeffs()), 0.0, 1.0))
        ratios = [1.0]
        if np.linalg.norm(delta) > 0:
            ratios.append(self.params["root_speed"] * dt / np.linalg.norm(delta))
        if angle > 0:
            ratios.append(self.params["root_rotation_speed"] * dt / angle)
        for name, value in zip(self.targets.servo_names, joint_delta):
            speed = (
                self.params["support_joint_speed"]
                if name.startswith("front_arm")
                else self.params["joint_speed"]
            )
            if abs(value) > 0:
                ratios.append(speed * dt / abs(value))
        fraction = min(ratios)
        return (
            dict(
                target,
                cog=previous["cog"] + fraction * delta,
                cog_vel=fraction * delta / dt,
                joints=previous["joints"] + fraction * joint_delta,
                rot=qa.slerp(fraction, qb).coeffs().copy(),
            ),
            fraction >= 1.0,
        )

    def converge(self, t, pos_tol, vel_tol, joint_tol, timeout):
        target = self.targets.still(t)
        deadline = time.monotonic() + timeout
        previous = rospy.get_time()
        while active(self.robot):
            now = rospy.get_time()
            dt, previous = min(max(now - previous, 0.0), 1.0 / self.rate), now
            try:
                if self.ready():
                    if dt > 0 and self._converge_step(
                        target, pos_tol, vel_tol, joint_tol, dt
                    ):
                        return True
                    if dt == 0:
                        self.hold_last()
            except (RuntimeError, rospy.ROSException) as error:
                self.hold_last()
                rospy.logwarn_throttle(2.0, "unhook convergence pending: %s" % error)
            if time.monotonic() >= deadline:
                return False  # The caller retries; this is not a node exit.
            time.sleep(1.0 / self.rate)
        return False

    def _converge_step(self, target, pos_tol, vel_tol, joint_tol, dt):
        command, at_plan = self._toward_plan(target, dt)
        if not self.send(command):
            return False
        measured = self.feedback()
        pos_error = np.linalg.norm(self.robot.getCogPos() - target["cog"])
        velocity = np.linalg.norm(self.robot.getCogLinVel())
        joint_error = max(
            (
                abs(measured[n] - value)
                for n, value in zip(self.targets.servo_names, target["joints"])
            ),
            default=0.0,
        )
        measured_rot = np.asarray(self.robot.getBaseRot())
        angle_error = 2 * np.arccos(
            np.clip(abs(measured_rot @ target["rot"]), 0.0, 1.0)
        )
        rospy.loginfo_throttle(
            2.0,
            "unhook pending: CoG %.1f mm, %.3f m/s, joints %.3f rad, attitude %.3f rad"
            % (1000 * pos_error, velocity, joint_error, angle_error),
        )
        return (
            at_plan
            and pos_error < pos_tol
            and velocity < vel_tol
            and joint_error < joint_tol
            and angle_error < joint_tol
        )
