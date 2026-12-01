#!/usr/bin/env python3
"""Evaluation of the accuracy of the rear hand with and without the bar: from the same hooked posture
of the plan, the hand is sent to the same targets in the world by the hanging whole-body IK
(hanging_follower.py), once hanging on the bar and once with no bar, and the hand of the robot (its
estimated baselink pose and joint states), the targets, the thrust of the rotors and the joint torques
of the whole-body QP are logged.

  # 1. to the hooked posture of the plan: the same trajectory in both conditions
  #    with the bar:    the hook contact switched on at the hook (operator OK)
  rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=stop
  #    without the bar: the same motion, no contact switched (operator OK at the hook)
  rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=stop _switch_contacts:=false
  # 2. the targets
  rosrun gimbalrotor hand_accuracy_test.py __ns:=gimbalrotor _contact:=true    # with the bar
  rosrun gimbalrotor hand_accuracy_test.py __ns:=gimbalrotor _contact:=false   # without the bar

By default the IK starts from the settled measured body pose and encoder angles, not from the
nominal frame of the plan. The previous navigation/servo targets are left alone while the contact
load settles. ~start_from_measurement:=false restores the old plan-frame initialization.
During motion the hand error is computed from measured body/working-arm FK; hand motion capture
is reserved for independent evaluation and is not subscribed by this node. Supporting-arm motion
is slow and penalized. With contact on, fresh QP contact force and support torque/limit feedback
are required; a support joint near saturation may not increase its predicted signed torque.
Targets (~targets) remain world [x, z] coordinates (y from the initial measured plane), optionally
[x, z, dangle] with direction relative to the initial hand. Each target has MOVE, SETTLE and MEASURE
phases. ~return_to_start returns to the initial measured hand. The default finish is unhook; use ~finish:=hold to stay supported.

An unconverged target advances after ~move_timeout, SETTLE and MEASURE. A stale logging sample is
skipped. Startup feedback is retried for 5 wall seconds; an initialization/IK/logging failure then
skips the remaining experiment and proceeds to the requested finish through a finally block.

The end (~finish): "hold" the last target held (the contact as it is), or "unhook": a speed-limited
return to the plan, with fresh body/CoG/joint feedback required. Convergence timeouts and failed
contact-service requests are retried while hovering; they do not terminate the node. Once the
plan posture is reached and contact deactivation succeeds, the plan frame is held through its
ramp_time and ~unhook_wait (the load back onto the rotors), then the plan played backwards from the
frame to ~approach_window before its first contact at ~approach_speed_scale (the hook out through its
opening), held there: away from the bar and land by teleoperation. Stale feedback pauses this
sequence without advancing playback time. Shutdown or leaving hover interrupts it.

The IK bounds working-arm gravity torques and supporting-arm gravity/contact-force torques.
With contact on it uses the current QP force and torque/limit reports, with a no-increase rule for
all arm joints near saturation. The contact force is frozen within an IK solve; later force
redistribution and dynamic/thermal loads are not modeled here. The live whole-body controller
must continue enforcing its own limits. Missing/stale QP feedback stops sending new IK commands.

Primary output is ~sample (JSON std_msgs/String per cycle) and latched ~metadata, for rosbag.
CSV/YAML output is optional (~save_csv:=true). Output in ~output_dir:
<stamp>_<hover|perching>[_<label>].csv, one row per cycle (~rate of
hanging_teleop.yaml), and a .yaml of the conditions (the parameters, the frame, the plane, the hook).
Compare runs with scripts/analysis/compare_hand_accuracy.py. The IK parameters are those of
hanging_teleop.yaml (~ik_config to replace it), the experiment's in hand_accuracy_test.yaml (~config).
The active requested hand target is published on ~target_pose (geometry_msgs/PoseStamped, world)
throughout MOVE, SETTLE and MEASURE. In RViz add a Pose display for this topic; its x axis shows
the requested hand direction.
"""

import csv
import datetime
from contextlib import ExitStack
import json
import os
import threading
import time

import numpy as np
import pinocchio as pin
import rospkg
import rospy
import yaml
from geometry_msgs.msg import Point, PoseStamped, Quaternion, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from spinal.msg import FourAxisCommand

from gimbalrotor.hanging_follower import (
    FOLLOWER_KEYS, HangingFollower, JointStates, feedback_is_fresh, frame_configuration, switch_contact,
)
from gimbalrotor.accuracy_recovery import RecoveryTrajectoryPlayer, active, run_unhook
from gimbalrotor.robot_interface import GimbalrotorInterface
from gimbalrotor.trajectory_follower import Targets, load_params, resolve

CONFIG_DIR = os.path.join(rospkg.RosPack().get_path("gimbalrotor"), "config", "quad_with_dual_arm")
KEYS = {
    "contact",
    "hook_contact",
    "contact_wait",
    "label",
    "trajectory_file",
    "start_frame",
    "start_from_measurement",
    "converge_pos",
    "converge_vel",
    "converge_joint",
    "converge_timeout",
    "targets",
    "repetitions",
    "move_timeout",
    "tip_converge_pos",
    "tip_converge_angle",
    "tip_converge_hold",
    "settle_time",
    "measure_time",
    "return_to_start",
    "finish",
    "unhook_wait",
    "unhook_retry_interval",
    "thrust_wait_timeout",
    "approach_window",
    "approach_speed_scale",
    "output_dir",
    "save_csv",
}


class HandSettlingCheck:
    """Require the measured hand to remain inside the requested-goal tolerances."""

    def __init__(self, position_tolerance, angle_tolerance, hold_time):
        if min(position_tolerance, angle_tolerance) <= 0 or hold_time < 0:
            raise ValueError("invalid hand convergence tolerances")
        self.position_tolerance = position_tolerance
        self.angle_tolerance = angle_tolerance
        self.hold_time = hold_time
        self.since = None

    def update(self, measurement, goal, angle, now, reference_reached, track_direction):
        position_error = np.linalg.norm(np.asarray(goal) - measurement["tip"])
        angle_error = abs((angle - measurement["tip_angle"] + np.pi) % (2*np.pi) - np.pi)
        inside = (reference_reached and np.isfinite(position_error) and
                  position_error <= self.position_tolerance and
                  (not track_direction or angle_error <= self.angle_tolerance))
        if not inside:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.hold_time


class Latest:
    """The latest message of a topic (None before the first)."""

    def __init__(self, topic, kind):
        self.lock = threading.Lock()
        self.msg = None
        rospy.Subscriber(topic, kind, self._callback, queue_size=1)

    def _callback(self, msg):
        with self.lock:
            self.msg = msg

    def get(self):
        with self.lock:
            return self.msg


def columns(n_rotor, joints):
    names = [
        "t",
        "rep",
        "index",
        "phase",
        "goal_u",
        "goal_z",
        "goal_angle",
        "goal_x_world",
        "goal_y_world",
        "goal_z_world",
    ]
    names += ["ik_u", "ik_z", "ik_angle", "ik_hook_u", "ik_hook_z", "ik_pitch"]
    names += ["meas_u", "meas_z", "meas_angle", "meas_lateral", "meas_x", "meas_y", "meas_z_world"]
    names += ["meas_hook_u", "meas_hook_z", "meas_hook_lateral", "meas_com_u", "meas_com_z", "meas_pitch"]
    names += ["cog_cmd_x", "cog_cmd_y", "cog_cmd_z", "cog_x", "cog_y", "cog_z"]
    names += ["thrust_%d" % i for i in range(n_rotor)] + ["thrust_sum"]
    names += ["contact_fx", "contact_fy", "contact_fz"]
    # the joint torques of the statics of the whole-body QP and their limits (NaN without it)
    names += ["tau_%s" % j for j in joints] + ["tau_limit_%s" % j for j in joints] + ["qp_ok"]
    names += ["ik_tau_%s" % j for j in joints]
    names += ["ik_tau_saturated_%s" % j for j in joints] + ["ik_torque_backtracked"]
    names += ["target_converged", "ik_work_only"]
    return names


def start_index(data, start_frame):
    """The frame of start_frame: "hook" the first contact of the file (where perching_task.py stops with
    after_hook "stop"), or a frame number."""
    if start_frame == "hook":
        index = next((k for k, f in enumerate(data["frames"]) if f["contacts"]), None)
        if index is None:
            raise RuntimeError("the trajectory has no contact")
        return index
    index = int(start_frame)
    if not 0 <= index < len(data["frames"]):
        raise RuntimeError("start_frame %d out of the %d frames" % (index, len(data["frames"])))
    return index


def main():
    rospy.init_node("hand_accuracy_test")
    target_pub = rospy.Publisher("~target_pose", PoseStamped, queue_size=1, latch=True)
    p = load_params(os.path.join(CONFIG_DIR, "hand_accuracy_test.yaml"), KEYS)
    p.update(load_params(os.path.join(CONFIG_DIR, "hanging_teleop.yaml"), FOLLOWER_KEYS, "~ik_config", True))
    robot_ns = rospy.get_namespace().rstrip("/")
    robot = GimbalrotorInterface(robot_ns=robot_ns, joint_group=p["joint_group"])
    thrust = Latest(robot_ns + "/four_axes/command", FourAxisCommand)
    force = Latest("%s/whole_body/contacts/%s/force" % (robot_ns, p["hook_contact"]), WrenchStamped)
    torque = Latest(robot_ns + "/whole_body/joint_torque", JointState)

    # the starting frame of the plan
    with open(resolve(p["trajectory_file"])) as f:
        data = json.load(f)
    index0 = start_index(data, p["start_frame"])
    plan_targets = Targets(data, rospy.get_param("robot_description"))
    player = RecoveryTrajectoryPlayer(robot, plan_targets, JointStates(robot_ns), p)
    t0 = plan_targets.time_of(index0)
    rospy.loginfo("the start: frame %d (%.2f s) of %s", index0, t0, p["trajectory_file"])

    contact = bool(p["contact"])
    condition = "perching" if contact else "hover"
    rospy.loginfo("waiting for the hover state")
    if not robot.waitForState(robot.HOVER_STATE):
        return
    if not switch_contact(robot_ns, p["hook_contact"], contact) and contact:
        rospy.logerr("the hook contact cannot be switched on: skipping accuracy measurement")
        if p["finish"] == "unhook" and active(robot):
            unhook(p, robot, player, plan_targets, t0, contact)
        return
    rospy.loginfo("%s: waiting %.1f s for the load of the contact to move", condition, p["contact_wait"])
    if p["start_from_measurement"]:
        # Do not pull the loaded support arm/body back to the nominal plan before the experiment.
        ramp = float(rospy.get_param(f"{robot_ns}/controller/whole_body/contacts/{p['hook_contact']}/ramp_time", 5.0))
        rospy.sleep(max(float(p["contact_wait"]), ramp))
    else:
        if not player.hold(t0, float(p["contact_wait"])):
            return
        if not player.converge(t0, p["converge_pos"], p["converge_vel"], p["converge_joint"], p["converge_timeout"]):
            rospy.logwarn("the robot is not at frame %d: skipping measurement and proceeding to finish", index0)
            if p["finish"] == "unhook" and active(robot):
                unhook(p, robot, player, plan_targets, t0, contact)
            return

    follower = None
    try:
        start = None if p["start_from_measurement"] else lambda ik: frame_configuration(ik, data, index0)
        follower = HangingFollower(robot, p, start=start)
        run_accuracy(p, robot, follower, thrust, force, torque, target_pub, condition, contact, index0)
    except rospy.ROSInterruptException:
        rospy.logwarn("accuracy test interrupted by shutdown or leaving hover")
    except Exception as error:
        rospy.logerr("accuracy test aborted (%s); proceeding to the requested finish", error)
    finally:
        if p["finish"] == "unhook" and active(robot):
            player.inherit_command(follower)
            if not unhook(p, robot, player, plan_targets, t0, contact):
                rospy.logwarn("unhook interrupted by shutdown or leaving hover")
        elif p["finish"] == "hold":
            player.inherit_command(follower)
            rospy.loginfo("accuracy test ended: holding the last command")


def run_accuracy(p, robot, follower, thrust, force, torque, target_pub, condition, contact, index0):
    robot_ns = robot.robot_ns
    ik = follower.ik
    start_tip, start_angle = follower.f.tip.copy(), follower.f.tip_angle
    rospy.loginfo(
        "IK start (%s): hook %s, hand %s (world), hand direction %.3f rad in the plane",
        "measured" if p["start_from_measurement"] else "plan",
        ik.from_plane(ik.hook_target).round(3),
        ik.from_plane(start_tip).round(3),
        start_angle,
    )

    goals = []
    for target in p["targets"]:
        target = [float(v) for v in target]
        if len(target) not in (2, 3):
            rospy.logerr("~targets: [x, z] or [x, z, dangle] each, not %s", target)
            return
        point = ik.from_plane(np.zeros(2))  # y of the plane
        point[0], point[2] = target[0], target[1]
        goals.append((ik.to_plane(point), start_angle + (target[2] if len(target) == 3 else 0.0)))
    sequence = [(rep, i, g) for rep in range(int(p["repetitions"])) for i, g in enumerate(goals)]
    if p["return_to_start"]:
        sequence.append((-1, -1, (start_tip, start_angle)))

    thrust_deadline = time.monotonic() + float(p["thrust_wait_timeout"])
    while active(robot) and thrust.get() is None:
        rospy.logwarn_throttle(2.0, "waiting for %s/four_axes/command", robot_ns)
        if time.monotonic() >= thrust_deadline:
            rospy.logwarn("no thrust telemetry: skipping accuracy measurement and proceeding to finish")
            return
        time.sleep(0.1)
    if not active(robot):
        return
    n_rotor = len(thrust.get().base_thrust)

    output_dir = os.path.expanduser(p["output_dir"])
    if p["save_csv"]:
        os.makedirs(output_dir, exist_ok=True)
    name = datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + condition
    if p["label"]:
        name += "_" + str(p["label"])
    path = os.path.join(output_dir, name)
    meta = {
        "condition": condition,
        "contact": contact,
        "label": p["label"],
        "trajectory_file": p["trajectory_file"],
        "start_frame": index0,
        "start_from_measurement": bool(p["start_from_measurement"]),
        "initial_configuration": ik.template.tolist(),
        "start_tip": start_tip.tolist(),
        "start_tip_world": ik.from_plane(start_tip).tolist(),
        "start_angle": float(start_angle),
        "hook": ik.hook_target.tolist(),
        "hook_world": ik.from_plane(ik.hook_target).tolist(),
        "plane_origin": ik.origin.tolist(),
        "plane_yaw": float(ik.yaw),
        "n_rotor": n_rotor,
        "params": p,
    }
    # The bag is the primary experiment record. Publish before motion so a recorder
    # captures the initial geometry as well as the exact MOVE/SETTLE/MEASURE phases.
    sample_pub = rospy.Publisher("~sample", String, queue_size=10)
    metadata_pub = rospy.Publisher("~metadata", String, queue_size=1, latch=True)
    metadata_pub.publish(String(data=json.dumps(meta)))
    if p["save_csv"]:
        with open(path + ".yaml", "w") as f:
            yaml.safe_dump(meta, f, sort_keys=False)

    timer = rospy.Rate(float(p["rate"]))
    with ExitStack() as stack:
        f = stack.enter_context(open(path + ".csv", "w", newline="")) if p["save_csv"] else None
        writer = csv.writer(f) if f is not None else None
        names = columns(n_rotor, ik.joint_names)
        if writer is not None:
            writer.writerow(names)
        rospy.loginfo(
            "%s: %d targets x %d; record ~sample, ~metadata and mocap points in rosbag",
            condition, len(goals), int(p["repetitions"])
        )
        for rep, index, (goal, goal_angle) in sequence:
            target_pose = PoseStamped()
            target_pose.header.frame_id = "world"
            target_pose.pose.position = Point(*ik.from_plane(goal))
            # Match hanging_teleop: x along the hand, y normal to the IK plane.
            target_pose.pose.orientation = Quaternion(
                *pin.Quaternion(pin.rpy.rpyToMatrix(0.0, -goal_angle, ik.yaw)).coeffs())
            rospy.loginfo("rep %d target %d: %s (world)", rep, index, ik.from_plane(goal).round(3))
            phase, phase_start = "move", rospy.get_time()
            convergence = HandSettlingCheck(p["tip_converge_pos"], p["tip_converge_angle"], p["tip_converge_hold"])
            while not rospy.is_shutdown():
                target_pose.header.stamp = rospy.Time.now()
                target_pub.publish(target_pose)
                now = rospy.get_time()
                target_converged = convergence.update(
                    follower.feedback, goal, goal_angle, now, follower.reached(goal, goal_angle), p["track_direction"])
                if phase == "move" and (target_converged or now - phase_start > p["move_timeout"]):
                    if not target_converged:
                        rospy.logwarn("target %d did not settle in %.1f s: measured hand error %.1f mm; "
                                      "recording this target as unconverged", index, p["move_timeout"],
                                      1e3 * np.linalg.norm(np.asarray(goal) - follower.feedback["tip"]))
                    phase, phase_start = "settle", now
                elif phase == "settle" and now - phase_start > p["settle_time"]:
                    phase, phase_start = "measure", now
                elif phase == "measure" and now - phase_start > p["measure_time"]:
                    break
                if not follower.step(goal, goal_angle):
                    rospy.logwarn("accuracy motion interrupted; skipping remaining targets and proceeding to finish")
                    return
                try:
                    values = row(rospy.get_time(), rep, index, phase, goal, goal_angle, follower,
                                 robot, thrust, force, torque, n_rotor, target_converged)
                    sample = dict(zip(names, values))
                    ik_world = ik.from_plane(np.array([sample["ik_u"], sample["ik_z"]]))
                    sample.update(zip(("ik_x_world", "ik_y_world", "ik_z_world"), ik_world))
                    # Null represents unavailable telemetry in strict JSON.
                    sample = {key: (value if isinstance(value, str) or np.isfinite(value) else None)
                              for key, value in sample.items()}
                    sample_pub.publish(String(data=json.dumps(sample, allow_nan=False)))
                    if writer is not None:
                        writer.writerow(values)
                except RuntimeError as error:
                    rospy.logwarn_throttle(2.0, "skipping a measurement sample: %s" % error)
                timer.sleep()
            if f is not None:
                f.flush()
    rospy.loginfo("accuracy motion finished")


def unhook(p, robot, player, plan_targets, t0, contact):
    """Use the same exit sequence as the independent unhook.py node."""
    return run_unhook(p, robot, player, plan_targets, t0, contact, contact_switch=switch_contact)


def row(now, rep, index, phase, goal, goal_angle, follower, robot, thrust, force, torque, n_rotor, target_converged=False):
    ik_f, x = follower.f, follower.x
    m = follower.measure()
    cog = robot.getCogPos()
    cog = [np.nan] * 3 if cog is None else list(cog)
    command = thrust.get()
    thrusts = list(command.base_thrust)[:n_rotor] if command is not None else [np.nan] * n_rotor
    wrench = force.get()
    contact = [np.nan] * 3 if wrench is None else [wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z]
    values = [now, rep, index, phase, goal[0], goal[1], goal_angle, *follower.ik.from_plane(goal)]
    values += [ik_f.tip[0], ik_f.tip[1], ik_f.tip_angle, ik_f.hook[0], ik_f.hook[1], x[2]]
    values += [m["tip"][0], m["tip"][1], m["tip_angle"], m["tip_lateral"], *m["tip_world"]]
    values += [m["hook"][0], m["hook"][1], m["hook_lateral"], m["com"][0], m["com"][1], m["pitch"]]
    values += list(follower.cog) + cog
    values += thrusts + [float(np.sum(thrusts))]
    values += contact
    # the QP publishes its torques only when it succeeds: a stale message means it failed (the usual
    # allocation, without the contact) or that there is no whole-body controller
    msg = torque.get()
    fresh = feedback_is_fresh(msg, rospy.get_time(), 0.1)
    tau = dict(zip(msg.name, zip(msg.effort, msg.position))) if fresh else {}
    joints = follower.ik.joint_names
    values += [tau[j][0] if j in tau else np.nan for j in joints]
    values += [tau[j][1] if j in tau else np.nan for j in joints]
    values += [int(fresh)]
    values += list(follower.result.predicted_torque)
    values += [int(value) for value in follower.result.torque_saturated]
    values += [int(follower.result.torque_blocked)]
    values += [int(target_converged), int(follower.result.work_only)]
    return values


if __name__ == "__main__":
    main()
