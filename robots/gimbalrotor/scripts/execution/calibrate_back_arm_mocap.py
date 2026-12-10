#!/usr/bin/env python3
"""Ground-only arm calibration; remain alive for latched static and live mocap TF."""
from collections import deque, defaultdict
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import threading
import time

import numpy as np
import rospy
import rospkg
import yaml
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import UInt8
from gimbalrotor.mocap_hand_calibration import (
    check_back_arm_joint1, HandModel, Observation, WorkingArmCollision, fit_positions, mean_pose,
    smooth_segment, transform, transform_dict,
)

BACK = ["back_arm_joint%d" % i for i in (1, 2, 3)]
FRONT = ["front_arm_joint%d" % i for i in (1, 2, 3)]


def pose_matrix(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def tf_message(parent, child, T, stamp):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent.lstrip("/"), child.lstrip("/"), stamp
    d = transform_dict(T)
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = d["xyz"]
    msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = d["xyzw"]
    return msg


class Calibrator:
    def __init__(self):
        package = Path(rospkg.RosPack().get_path("gimbalrotor"))
        with open(rospy.get_param("~config", str(package / "config/quad_with_dual_arm/back_arm_mocap_calibration.yaml"))) as stream:
            self.c = yaml.safe_load(stream)
        for key in self.c:
            self.c[key] = rospy.get_param("~" + key, self.c[key])
        self.lock = threading.Lock()
        self.poses = dict(base=deque(maxlen=1000), hand=deque(maxlen=1000))
        # Separate publishers may provide arm and gimbal feedback; merge by joint name/stamp.
        self.joints = defaultdict(lambda: deque(maxlen=1000))
        self.flight, self.world = None, None
        self.raw, self.window_statistics = [], []
        self.base_extrinsic = transform(**self.c["base_marker_to_base"])
        prefix = rospy.get_param("~tf_prefix", rospy.get_namespace().strip("/") + "/calibration").strip("/")
        if not prefix:
            raise ValueError("tf_prefix must not be empty")
        self.frames = dict(base_marker=prefix + "/base_marker", base=prefix + "/base")
        self.static = tf2_ros.StaticTransformBroadcaster()
        self.dynamic = tf2_ros.TransformBroadcaster()
        topics = [rospy.resolve_name(self.c[("base_pose_topic" if k == "base" else "hand_point_topic")]) for k in ("base", "hand")]
        if topics[0] == topics[1]:
            raise ValueError("base and hand must use DIFFERENT mocap topics")
        rospy.loginfo("Base mocap: %s; hand point: %s", *topics)
        self.subscribers = [
            rospy.Subscriber(topics[0], PoseStamped, self.pose_callback, callback_args="base", queue_size=100),
            rospy.Subscriber(topics[1], PointStamped, self.pose_callback, callback_args="hand", queue_size=100),
            rospy.Subscriber(self.c["joint_states_topic"], JointState, self.joint_callback, queue_size=100),
            rospy.Subscriber(self.c["flight_state_topic"], UInt8, self.flight_callback, queue_size=10),
        ]
        self.publisher = None
        self.result_file = Path(os.path.expanduser(rospy.get_param("~result_file", str(Path(self.c["output_dir"]) / "latest.yaml"))))

    def pose_callback(self, msg, kind):
        try:
            if kind == "hand":
                T = np.eye(4)
                T[:3, 3] = [msg.point.x, msg.point.y, msg.point.z]
                if not np.isfinite(T).all():
                    raise ValueError("nonfinite hand point")
            else:
                T = pose_matrix(msg)
            if not msg.header.frame_id or msg.header.stamp == rospy.Time():
                return
            world = msg.header.frame_id.lstrip("/")
            with self.lock:
                self.poses[kind].append((msg.header.stamp.to_sec(), world, T))
            if self.world == world and kind == "base":
                self.dynamic.sendTransform(tf_message(world, self.frames[kind + "_marker"], T, msg.header.stamp))
        except (ValueError, np.linalg.LinAlgError) as error:
            rospy.logwarn_throttle(5, "Invalid mocap pose: %s" % error)

    def joint_callback(self, msg):
        stamp = msg.header.stamp.to_sec()
        if stamp <= 0:
            return
        with self.lock:
            for name, value in zip(msg.name, msg.position):
                if np.isfinite(value):
                    self.joints[name].append((stamp, value))

    def flight_callback(self, msg):
        with self.lock:
            self.flight = (msg.data, time.monotonic())

    def ground_check(self):
        if rospy.is_shutdown():
            raise RuntimeError("ROS is shutting down")
        with self.lock:
            state = self.flight
        if state is None or time.monotonic() - state[1] > self.c["feedback_timeout_s"] or state[0] != 0:
            raise RuntimeError("fresh flight_state=ARM_OFF(0) required; stopped joint commands")

    def fresh(self, stamp, now):
        return -self.c["future_tolerance_s"] <= now-stamp <= self.c["feedback_timeout_s"]

    def snapshot(self):
        now = rospy.Time.now().to_sec()
        with self.lock:
            if not all(self.poses.values()):
                raise RuntimeError("waiting for both mocap topics")
            hand = self.poses["hand"][-1]
            base = min(self.poses["base"], key=lambda b: abs(b[0]-hand[0]))
            if base[1] != hand[1]:
                raise RuntimeError("base/hand mocap must share one world frame")
            if abs(base[0]-hand[0]) > self.c["mocap_sync_tolerance_s"] or not all(self.fresh(p[0],now) for p in (base,hand)):
                raise RuntimeError("mocap stale or unsynchronized")
            required = FRONT + BACK + [n for n in self.model.indices if n.startswith("gimbal")]
            values = {}
            for name in required:
                history = self.joints.get(name)
                if not history:
                    raise RuntimeError("missing joint feedback: " + name)
                if name == BACK[0]:
                    check_back_arm_joint1(history[-1][1])
                stamp, value = min(history, key=lambda p: abs(p[0]-hand[0]))
                if name == BACK[0]:
                    check_back_arm_joint1(value)
                if not self.fresh(stamp,now) or abs(stamp-hand[0]) > self.c["joint_sync_tolerance_s"]:
                    raise RuntimeError("joint feedback stale or unsynchronized: " + name)
                values[name] = value
        return values, base, hand

    def command(self, goal):
        check_back_arm_joint1(goal[0])
        self.ground_check()
        joints, _, _ = self.snapshot()
        if any(abs(joints[n]-self.initial_joints[n]) > .03 for n in FRONT):
            raise RuntimeError("support arm moved during calibration; stopped")
        actual = self.model.configuration(joints)
        q = actual.copy()
        for name, value in zip(BACK, goal):
            q[self.model.indices[name]] = value
        blocked = self.collision.check(actual, self.c["collision_margin_m"]) + self.collision.check(q, self.c["collision_margin_m"])
        if blocked:
            raise RuntimeError("self collision or insufficient clearance: %s" % blocked)
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name, msg.position = BACK, list(map(float,goal))
        # Never populate effort: it would issue servo torque commands.
        self.publisher.publish(msg)

    def move(self, start, end):
        rospy.loginfo("Back arm target [rad]: %s", np.asarray(end).tolist())
        points, dt = smooth_segment(start,end,self.c["max_joint_speed_rad_s"],
                                    self.c["max_joint_acceleration_rad_s2"],self.c["motion_rate_hz"])
        deadline = time.monotonic()
        for point in points:
            self.command(point)
            deadline += dt
            time.sleep(max(0,deadline-time.monotonic()))
        limit, stable = time.monotonic()+self.c["reach_timeout_s"], None
        while time.monotonic() < limit:
            self.command(end)
            joints, _, _ = self.snapshot()
            if np.max(np.abs(np.array([joints[n] for n in BACK])-end)) <= self.c["joint_tolerance_rad"]:
                stable = stable or time.monotonic()
                if time.monotonic()-stable >= self.c["settle_time_s"]:
                    return
            else:
                stable = None
            time.sleep(.02)
        joints, _, _ = self.snapshot()
        actual = np.array([joints[n] for n in BACK])
        raise RuntimeError(
            "joint target did not settle: target_rad=%s measured_rad=%s error_rad=%s; "
            "required abs(error)<=%.4f rad continuously for %.2f s within %.2f s" %
            (np.asarray(end).tolist(), actual.tolist(), (actual-end).tolist(),
             self.c["joint_tolerance_rad"], self.c["settle_time_s"], self.c["reach_timeout_s"]))

    def collect(self, index):
        samples, stamps, joint_vectors = [], [], []
        start, last = time.monotonic(), None
        while time.monotonic()-start < self.c["sample_timeout_s"]:
            self.ground_check()
            joints, base, hand = self.snapshot()
            if self.world is not None and hand[1] != self.world:
                raise RuntimeError("mocap world frame changed")
            self.world = hand[1]
            key = hand[0]
            if key != last:
                Z = np.eye(4)
                Z[:3, 3] = (np.linalg.inv(base[2] @ self.base_extrinsic) @
                             np.r_[hand[2][:3, 3], 1])[:3]
                samples.append(Observation(self.model.configuration(joints),Z,index))
                joint_vectors.append([joints[n] for n in BACK])
                stamps.append(hand[0])
                self.raw.append(dict(pose_index=index,base_stamp=base[0],hand_stamp=hand[0],world=hand[1],
                                     joints=joints,base_marker=base[2].tolist(),hand_point_world_m=hand[2][:3,3].tolist(),marker_in_base_m=Z[:3,3].tolist()))
                last = key
            if len(samples) >= self.c["minimum_samples"] and stamps[-1]-stamps[0] >= self.c["sample_time_s"]:
                break
            time.sleep(.005)
        if len(samples) < self.c["minimum_samples"] or stamps[-1]-stamps[0] < self.c["sample_time_s"]:
            raise RuntimeError("insufficient synchronized samples at pose %d" % index)
        if np.max(np.std(joint_vectors,axis=0)) > self.c["joint_settle_std_rad"]:
            raise RuntimeError("encoder angles not stationary at pose %d" % index)
        Zmean = mean_pose([s.marker_in_base for s in samples])
        deviations = np.array([s.marker_in_base[:3,3]-Zmean[:3,3] for s in samples])
        std = np.std(deviations,axis=0)
        if max(std) > self.c["max_window_position_std_m"]:
            raise RuntimeError("mocap not stationary at pose %d" % index)
        self.window_statistics.append(dict(pose_index=index,samples=len(samples),
                                           joint_std_rad=np.std(joint_vectors,axis=0).tolist(),relative_position_std_m=std.tolist()))
        rospy.loginfo("Pose %d: %d synchronized samples",index+1,len(samples))
        return Observation(np.mean([s.q for s in samples],axis=0),Zmean,index)

    def publish(self, result):
        if result.get("schema") != 2:
            raise ValueError("unsupported calibration result schema")
        self.frames, self.world = result["frames"], result["world_frame"]
        self.base_extrinsic = transform(**result["base_marker_to_base"])
        now = rospy.Time.now()
        # A point has no measured orientation: publish only the known base extrinsic.
        self.static.sendTransform([
            tf_message(self.frames["base_marker"],self.frames["base"],self.base_extrinsic,now),
        ])
        rospy.loginfo("Base TF active: %s; point calibration saved for offline evaluation.", self.frames["base"])

    def run(self):
        if rospy.get_param("~publish_only",False):
            with self.result_file.open() as stream:
                self.publish(yaml.safe_load(stream))
            return
        description_param = self.c["robot_description_param"]
        if description_param == "auto":
            description_param = rospy.search_param("robot_description")
        if not description_param or not rospy.has_param(description_param):
            raise ValueError(
                "robot_description not found; check 'rosparam list' on this master and set "
                "robot_description_param:=/gimbalrotor/robot_description (or its actual path)")
        self.c["robot_description_param"] = rospy.resolve_name(description_param)
        rospy.loginfo("Robot model: %s", self.c["robot_description_param"])
        urdf = rospy.get_param(description_param)
        self.model = HandModel(urdf,self.c["base_frame"],self.c["hand_frame"])
        self.collision = WorkingArmCollision(self.model, self.c["hand_collision_radius_m"])
        poses = np.asarray(self.c["poses"],float)
        if poses.ndim != 2 or poses.shape[1] != 3 or len(poses) < 8 or not np.isfinite(poses).all():
            raise ValueError("poses must contain at least eight finite three-joint configurations")
        for pose in poses:
            check_back_arm_joint1(pose[0])
        for key in ("motion_rate_hz","max_joint_speed_rad_s","max_joint_acceleration_rad_s2","joint_tolerance_rad",
                    "joint_settle_std_rad","settle_time_s","reach_timeout_s","sample_time_s","sample_timeout_s",
                    "minimum_samples","feedback_timeout_s","mocap_sync_tolerance_s","joint_sync_tolerance_s",
                    "length_bound_m","position_sigma_m","max_position_rmse_m",
                    "max_window_position_std_m", "hand_collision_radius_m", "collision_margin_m"):
            if not np.isfinite(self.c[key]) or self.c[key] <= 0:
                raise ValueError("invalid positive setting: " + key)
        if self.c["future_tolerance_s"] < 0:
            raise ValueError("future tolerance must be nonnegative")
        wait_until = time.monotonic()+10
        while True:
            try:
                self.ground_check()
                self.initial_joints, _, _ = self.snapshot()
                break
            except RuntimeError:
                if time.monotonic() >= wait_until:
                    raise
                time.sleep(.05)
        initial = np.array([self.initial_joints[n] for n in BACK])
        # Precheck every sample of the outward and return paths before the first command.
        previous = initial
        for goal in list(poses)+[initial]:
            points,_ = smooth_segment(previous,goal,self.c["max_joint_speed_rad_s"],
                                      self.c["max_joint_acceleration_rad_s2"],self.c["motion_rate_hz"])
            for point in points:
                check_back_arm_joint1(point[0])
                q = self.model.configuration(self.initial_joints)
                for name,value in zip(BACK,point):
                    idx = self.model.indices[name]
                    if not self.model.model.lowerPositionLimit[idx]-1e-6 <= value <= self.model.model.upperPositionLimit[idx]+1e-6:
                        raise ValueError("pose outside joint limit: " + name)
                    q[idx] = value
                blocked = self.collision.check(q, self.c["collision_margin_m"])
                if blocked:
                    raise ValueError("calibration path lacks clearance (including initial/return pose); manually prepare an open back arm near [0.4, -1.9, -0.6] rad: %s" % blocked)
            previous = goal
        self.publisher = rospy.Publisher(self.c["joint_command_topic"],JointState,queue_size=1)
        deadline = time.monotonic()+5
        while self.publisher.get_num_connections() == 0:
            self.ground_check()
            if time.monotonic() > deadline:
                raise RuntimeError("no arm joint command subscriber")
            time.sleep(.05)
        out = Path(os.path.expanduser(self.c["output_dir"])) / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        out.mkdir(parents=True,exist_ok=False)
        observations = []
        try:
            previous = initial
            for index,goal in enumerate(poses):
                self.move(previous,goal)
                observations.append(self.collect(index))
                previous = goal
            self.move(previous,initial)
            result = fit_positions(self.model,observations,self.c["length_bound_m"],self.c["position_sigma_m"])
            for key in ("train","validation"):
                values = result[key]
                if values["position_rmse_m"] > self.c["max_position_rmse_m"]:
                    raise ValueError("calibration quality failed (%s): %s" % (key,values))
            result.update(schema=2,frames=self.frames,world_frame=self.world,
                          window_statistics=self.window_statistics,base_marker_to_base=transform_dict(self.base_extrinsic),
                          base_frame=self.c["base_frame"],tip_frame=self.c["hand_frame"],length_joints=self.model.length_joints,
                          encoder_offsets_fitted=False,urdf_sha256=hashlib.sha256(urdf.encode()).hexdigest(),
                          base_pose_topic=rospy.resolve_name(self.c["base_pose_topic"]),hand_point_topic=rospy.resolve_name(self.c["hand_point_topic"]),
                          joint_states_topic=rospy.resolve_name(self.c["joint_states_topic"]),
                          created_at=datetime.now().isoformat(),output_directory=str(out),
                          original_urdf_file=str(out/"original_robot.urdf"))
            (out/"original_robot.urdf").write_text(urdf)
            (out/"corrected_robot.urdf").write_text(self.model.corrected_urdf(result["length_corrections_m"]))
            (out/"result.yaml").write_text(yaml.safe_dump(result,sort_keys=False))
            self.result_file.parent.mkdir(parents=True,exist_ok=True)
            temporary = self.result_file.with_suffix(".tmp.yaml")
            temporary.write_text(yaml.safe_dump(result,sort_keys=False))
            temporary.replace(self.result_file)
            self.publish(result)
            rospy.loginfo("Validation position RMSE %.3f -> %.3f mm; result: %s",
                          1000*result["nominal_validation"]["position_rmse_m"],1000*result["validation"]["position_rmse_m"],self.result_file)
        finally:
            (out/"samples.json").write_text(json.dumps(self.raw,indent=2))
            (out/"settings.yaml").write_text(yaml.safe_dump(self.c,sort_keys=False))


def main():
    rospy.init_node("calibrate_back_arm_mocap",anonymous=False)
    try:
        calibrator = Calibrator()
        calibrator.run()
        rospy.spin()
    except (RuntimeError,ValueError,KeyError,OSError,rospy.ROSException) as error:
        rospy.logfatal("Calibration stopped: %s",error)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
