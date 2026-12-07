#!/usr/bin/env python3
"""Independent exit from the bar, leaving the robot hovering for manual landing.

  rosrun gimbalrotor unhook.py __ns:=gimbalrotor

Motion-node switching is managed by the operator; this script does not stop
nodes or wait for publisher registration changes. Does not import or require
the hand_accuracy_test node. Never arms, takes off, or initiates landing. Feedback
loss pauses the exit; plan convergence and contact-service failures retry.
"""

import json
import os
import time

import rospkg
import rospy

from gimbalrotor.accuracy_recovery import RecoveryTrajectoryPlayer, run_unhook
from gimbalrotor.hanging_follower import JointStates
from gimbalrotor.robot_interface import GimbalrotorInterface
from gimbalrotor.trajectory_follower import Targets, load_params, resolve


KEYS = {
    "trajectory_file",
    "start_frame",
    "contact",
    "hook_contact",
    "joint_group",
    "rate",
    "feedback_timeout",
    "root_speed",
    "root_rotation_speed",
    "joint_speed",
    "support_joint_speed",
    "converge_pos",
    "converge_vel",
    "converge_joint",
    "converge_timeout",
    "unhook_retry_interval",
    "unhook_wait",
    "approach_window",
    "approach_speed_scale",
}


def hook_index(data, value):
    if value == "hook":
        index = next(
            (i for i, frame in enumerate(data["frames"]) if frame["contacts"]), None
        )
        if index is None:
            raise ValueError("unhook trajectory has no hook-contact frame")
        return index
    index = int(value)
    if not 0 <= index < len(data["frames"]):
        raise ValueError("unhook start_frame is outside the trajectory")
    return index


def main():
    rospy.init_node("unhook", anonymous=True)
    package = rospkg.RosPack().get_path("gimbalrotor")
    params = load_params(
        os.path.join(package, "config/quad_with_dual_arm/unhook.yaml"), KEYS
    )
    with open(resolve(params["trajectory_file"])) as stream:
        data = json.load(stream)
    index = hook_index(data, params["start_frame"])
    robot_ns = rospy.get_namespace().rstrip("/")
    robot = GimbalrotorInterface(robot_ns=robot_ns, joint_group=params["joint_group"])
    joints = JointStates(robot_ns)
    targets = Targets(data, rospy.get_param("robot_description"))
    player = RecoveryTrajectoryPlayer(robot, targets, joints, params)
    rospy.loginfo("standalone unhook: checking hover state; no takeoff is commanded")
    deadline = time.monotonic() + 2.0
    while (
        not rospy.is_shutdown()
        and robot.getFlightState() != robot.HOVER_STATE
        and time.monotonic() < deadline
    ):
        time.sleep(0.02)
    if rospy.is_shutdown() or robot.getFlightState() != robot.HOVER_STATE:
        rospy.logwarn(
            "standalone unhook requires the current hover state; no motion sent"
        )
        return
    rospy.loginfo("standalone unhook: return to plan, transfer load, leave the bar")
    if not run_unhook(
        params, robot, player, targets, targets.time_of(index), bool(params["contact"])
    ):
        rospy.logwarn("standalone unhook interrupted by shutdown or leaving hover")


if __name__ == "__main__":
    main()
