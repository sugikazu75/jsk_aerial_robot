#!/usr/bin/env python3
"""Control joints and walking from IPython with robot (also available as ri).

For walking, launch bringup.launch with walk:=True first.
"""

import math

import rospy
from aerial_robot_base.robot_interface import RobotInterface
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import SetBool, SetBoolRequest


class FlyingHumanoidInterface(RobotInterface):
    gimbal_names = ["gimbal1", "gimbal2"]
    joint_names = gimbal_names + [f"{side}leg_joint{i}" for side in ("l", "r") for i in range(1, 7)]

    def __init__(self, robot_ns="flying_humanoid", init_node=False):
        super().__init__(robot_ns=robot_ns, init_node=init_node)
        self.gimbal_ctrl_pub = rospy.Publisher(self.robot_ns + "/gimbals_ctrl", JointState, queue_size=1)
        self.set_gimbal_torque_client = rospy.ServiceProxy(self.robot_ns + "/gimbals/torque_enable", SetBool)

        self.plan_request_pub = rospy.Publisher(self.robot_ns + "/walk/plan_request", Int32, queue_size=1)
        self.walk_start_pub = rospy.Publisher(self.robot_ns + "/walk/start", Bool, queue_size=1)
        self.loaded_trajectory = None
        rospy.Subscriber(self.robot_ns + "/walk/trajectory_loaded", String, self.trajectoryLoadedCallback)
        rospy.sleep(0.5)  # wait for the connections

    def servo_on(self):
        self.set_joint_torque_client.call(SetBoolRequest(data=True))
        self.set_gimbal_torque_client.call(SetBoolRequest(data=True))

    def servo_off(self):
        self.set_joint_torque_client.call(SetBoolRequest(data=False))
        self.set_gimbal_torque_client.call(SetBoolRequest(data=False))

    def jointStateCallback(self, msg):
        # The base class filters out gimbals.
        self.joint_state = msg

    def moveJointAngleLinearly(self, target_joint_names, target_joint_angles, duration=3.0, freq=50.0):
        """Interpolate from the latest joint state to the requested angles in radians."""
        if not len(target_joint_names) or len(target_joint_names) != len(target_joint_angles):
            rospy.logerr("Specify one target angle per joint")
            return False
        if not math.isfinite(duration) or duration < 0 or not math.isfinite(freq) or freq <= 0:
            rospy.logerr("Invalid interpolation duration or frequency")
            return False

        state = self.joint_state
        positions = dict(zip(state.name, state.position))
        groups = {self.joint_ctrl_pub: [], self.gimbal_ctrl_pub: []}
        for name, target in zip(target_joint_names, target_joint_angles):
            if name not in self.joint_names or name not in positions:
                rospy.logerr("Cannot find joint %s", name)
                return False
            if not math.isfinite(target) or not math.isfinite(positions[name]):
                rospy.logerr("Invalid angle for %s", name)
                return False
            publisher = self.gimbal_ctrl_pub if name in self.gimbal_names else self.joint_ctrl_pub
            groups[publisher].append((name, positions[name], target))

        steps = max(1, int(duration * freq))
        for i in range(1, steps + 1):
            if rospy.is_shutdown():
                return False
            alpha = i / steps
            for publisher, joints in groups.items():
                if joints:
                    msg = JointState()
                    for name, start, target in joints:
                        msg.name.append(name)
                        msg.position.append(start + alpha * (target - start))
                    publisher.publish(msg)
            rospy.sleep(1.0 / freq)
        return True

    def init_pose(self, duration=3.0):
        return self.moveJointAngleLinearly(self.joint_names, [0.0] * len(self.joint_names), duration)

    def reset_pose(self, duration=3.0):
        leg = [0.0, 0.0, -0.5, 1.0, -0.5, 0.0]
        return self.moveJointAngleLinearly(self.joint_names, [0.0, 0.0] + leg * 2, duration)

    def gimbal_test(self, angle=0.0, duration=0.5):
        return self.moveJointAngleLinearly(self.gimbal_names, [angle, angle], duration)

    def trajectoryLoadedCallback(self, msg):
        self.loaded_trajectory = msg.data

    def plan(self, num_steps, timeout=600.0):
        """Plan a walk and wait until the walk controller loads it. Return the path of the trajectory CSV."""
        previous = self.loaded_trajectory
        self.plan_request_pub.publish(Int32(data=num_steps))
        rospy.loginfo("planning a walk of %d steps...", num_steps)

        # wait for this plan, not for another one (e.g. the standing one requested by the controller on start)
        def loaded():
            path = self.loaded_trajectory
            return path is not None and path != previous and "_%dsteps_" % num_steps in path

        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not loaded():
            if rospy.is_shutdown() or rospy.Time.now() > deadline:
                rospy.logerr("the walk trajectory was not loaded in %.0f s", timeout)
                return None
            rospy.sleep(0.1)

        rospy.loginfo("loaded %s", self.loaded_trajectory)
        return self.loaded_trajectory

    def walk(self, num_steps=None):
        """Replay the loaded trajectory. The robot must have taken off.

        With num_steps, plan a walk of num_steps from the current state first, then replay it.
        Return False if the planned trajectory was not loaded.
        """
        if num_steps is not None and self.plan(num_steps) is None:
            return False
        self.walk_start_pub.publish(Bool(data=True))
        return True

    def stop(self):
        """Stop and rewind the trajectory."""
        self.walk_start_pub.publish(Bool(data=False))


if __name__ == "__main__":
    from IPython import embed

    rospy.init_node("robot_interface")
    robot = ri = FlyingHumanoidInterface()
    embed()
