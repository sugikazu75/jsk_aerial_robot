#!/usr/bin/env python3
"""Replay recorded hand IK without a ROS master or robot commands.

rosrun gimbalrotor benchmark_hand_ik.py TAKE.bag RUN.csv --out-dir results

Uses RUN.yaml for the initial configuration and parameters. Sensor samples are
joined by bag receipt time to the preceding CSV row (an approximation of the
original cycle input). Previous commands are reconstructed from the CSV hand
pose and bag arm commands, so numerical drift does not accumulate. This is an
open-loop timing replay, not a closed-loop simulation or exact callback replay.
All timings use the wall clock. No publishers, services or robot interface exist.
"""

import argparse
import copy
import csv
import json
from pathlib import Path
import subprocess
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import proxsuite
import rosbag
import rospkg
import rospy
import yaml

from gimbalrotor.hanging_follower import (
    HangingFollower,
    HandFeedbackCorrection,
    IK_KEYS,
)
from gimbalrotor.hanging_ik import HangingIK, HangingIKConfig


class QPTimer:
    """Wrap the actual solver, retaining its unmodified settings and results."""

    def __init__(self):
        self.factory = proxsuite.proxqp.dense.QP
        self.calls = []

    def create(self, *args, **kwargs):
        qp = self.factory(*args, **kwargs)
        timer = self

        class Proxy:
            def __getattr__(self, name):
                return getattr(qp, name)

            def solve(self):
                start, cpu = time.perf_counter(), time.thread_time()
                qp.solve()
                info = qp.results.info
                timer.calls.append(
                    dict(
                        wall_ms=1000 * (time.perf_counter() - start),
                        cpu_ms=1000 * (time.thread_time() - cpu),
                        iterations=int(info.iter),
                        status=str(info.status),
                    )
                )

        return Proxy()


class Heartbeat:
    """A Python thread: large gaps indicate scheduling/GIL starvation, not ROS age."""

    def __init__(self):
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.previous = time.perf_counter()
        self.gap = 0.0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.wait(0.001):
            with self.lock:
                now = time.perf_counter()
                self.gap = max(self.gap, now - self.previous)
                self.previous = now

    def reset(self):
        with self.lock:
            self.gap = 0.0
            self.previous = time.perf_counter()

    def milliseconds(self):
        with self.lock:
            return 1000 * max(self.gap, time.perf_counter() - self.previous)


def load_samples(bag_path, rows, namespace, contact):
    suffixes = [
        "/uav/baselink/odom",
        "/joint_states",
        "/arm_joints_ctrl",
        "/whole_body/joint_torque",
        f"/whole_body/contacts/{contact}/force",
    ]
    topics = {namespace + s: s for s in suffixes}
    times = [float(r["t"]) for r in rows]
    # The first input precedes the first output by one nominal cycle.
    inputs = [times[0] - 0.02] + times[:-1]
    samples, latest, angles, commands, stamps = [], {}, {}, {}, {}
    command_history = []

    def snapshot():
        required = [suffixes[0], suffixes[3], suffixes[4]]
        if any(k not in latest for k in required) or not angles or not commands:
            raise RuntimeError(
                "bag lacks odometry, arm commands, joints, force or torques"
            )
        return dict(
            odom=latest[suffixes[0]],
            torque=latest[suffixes[3]],
            force=latest[suffixes[4]],
            joints=angles.copy(),
            commands=commands.copy(),
            stamps=stamps.copy(),
        )

    print("Reading bag sensor snapshots...", flush=True)
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, stamp in bag.read_messages(
            topics=list(topics), end_time=rospy.Time.from_sec(times[-1] + 0.1)
        ):
            now = stamp.to_sec()
            while len(samples) < len(inputs) and inputs[len(samples)] < now:
                samples.append(snapshot())
            suffix = topics[topic]
            latest[suffix] = msg
            stamps[suffix] = now
            if suffix == "/joint_states":
                angles.update(zip(msg.name, msg.position))
            elif suffix == "/arm_joints_ctrl":
                commands.update(zip(msg.name, msg.position))
                command_history.append((msg.header.stamp.to_sec(), commands.copy()))
    while len(samples) < len(inputs):
        samples.append(snapshot())
    # Publication precedes CSV logging, but bag receipt may follow it. Match
    # commands by their publication stamps, not receipt times, to recover the
    # actual previous IK output instead of an occasionally one-cycle-old one.
    command_history.sort(key=lambda item: item[0])
    command_times = np.array([item[0] for item in command_history])
    for sample, input_time in zip(samples, inputs):
        index = np.searchsorted(command_times, input_time, side="right") - 1
        if index < 0:
            raise RuntimeError("no preceding stamped arm command")
        sample["commands"] = command_history[index][1]
        sample["command_candidates"] = [
            item[1]
            for item in command_history[max(0, index - 2) : index + 3]
            if abs(item[0] - input_time) < 0.05
        ]
    return inputs, samples


def make_follower(urdf, meta):
    p = meta["params"]
    config = HangingIKConfig(**{k: p[k] for k in IK_KEYS if k in p})
    f = HangingFollower.__new__(HangingFollower)
    f.ik = HangingIK(urdf, config)
    f.x = f.ik.start(np.array(meta["initial_configuration"]))
    f.f = f.ik.features(f.x)
    f.p, f.dt = p, 1.0 / float(p["rate"])
    f.step_bound = f.dt * np.array(
        [p["root_speed"]] * 2
        + [p["root_rotation_speed"]]
        + [p["support_joint_speed"]] * 3
        + [p["joint_speed"]] * 3
    )
    f.tip, f.angle = f.f.tip.copy(), f.f.tip_angle
    f.last_step = np.zeros(9)
    f.cog_prev = None
    f.hand_feedback = HandFeedbackCorrection(p["feedback_time_constant"])
    f.contact_quaternion = [1.0, 0.0, 0.0, 0.0]
    # The real step implementation calls these sinks, which never send messages.
    f.robot = SimpleNamespace(
        sendCogTarget=lambda *a: True, sendJointTarget=lambda *a: None
    )
    return f


def set_sample(f, sample):
    pose = sample["odom"].pose.pose
    pos, rot = pose.position, pose.orientation
    q = f.ik.configuration(
        [pos.x, pos.y, pos.z], [rot.x, rot.y, rot.z, rot.w], sample["joints"]
    )
    f.measured_configuration = lambda: q.copy()
    force = sample["force"].wrench.force
    torque = sample["torque"]
    values = dict(zip(torque.name, zip(torque.effort, torque.position)))
    tau, limits = np.array([values[n] for n in f.ik.joint_names]).T
    local = np.array([force.x, force.y, force.z])
    f.contact_feedback = (
        SimpleNamespace(get=lambda *a: (local, tau, limits)) if f.p["contact"] else None
    )


def restore_command(f, row, sample):
    """Recover root translation from the recorded hand FK and command angles."""

    def reconstruct(commands):
        x = np.r_[
            0.0, 0.0, float(row["ik_pitch"]), [commands[n] for n in f.ik.joint_names]
        ]
        tip = f.ik.features(x).tip
        x[:2] = np.array([float(row["ik_u"]), float(row["ik_z"])]) - tip
        return x, f.ik.features(x)

    x, features = reconstruct(sample["commands"])
    if "ik_angle" in row and abs(features.tip_angle - float(row["ik_angle"])) > 1e-9:
        # Catch-up cycles can publish two commands at the same /clock value.
        # Resolve that ambiguity with the recorded angle and hook FK.
        def error(candidate):
            _, feat = candidate
            hook = np.array([float(row["ik_hook_u"]), float(row["ik_hook_z"])])
            return abs(feat.tip_angle - float(row["ik_angle"])) + np.linalg.norm(
                feat.hook - hook
            )

        x, features = min(
            [reconstruct(c) for c in sample["command_candidates"]], key=error
        )
    f.x, f.f = x, features


def measure_step(f, goal, angle, timer, heartbeat):
    timer.calls.clear()
    heartbeat.reset()
    start, cpu = time.perf_counter(), time.thread_time()
    if not f.step(goal, angle):
        raise RuntimeError("replayed IK step failed")
    wall, cpu_ms = 1000 * (time.perf_counter() - start), 1000 * (
        time.thread_time() - cpu
    )
    calls = timer.calls
    longest = max(calls, key=lambda c: c["wall_ms"]) if calls else {}
    return dict(
        wall_ms=wall,
        cpu_ms=cpu_ms,
        heartbeat_gap_ms=heartbeat.milliseconds(),
        qp_ms=sum(c["wall_ms"] for c in calls),
        qp_max_ms=max((c["wall_ms"] for c in calls), default=0),
        qp_calls=len(calls),
        qp_iterations_max=max((c["iterations"] for c in calls), default=0),
        qp_statuses=";".join(sorted(set(c["status"] for c in calls))),
        qp_slowest_status=longest.get("status", ""),
        qp_slowest_iterations=longest.get("iterations", 0),
        hook_soft=int(f.result.hook_soft),
        hook_error_mm=1000 * f.result.hook_error,
        tip_error_mm=1000 * f.result.tip_error,
        work_only=int(f.result.work_only),
    )


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("bag", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--namespace", default="/gimbalrotor")
    parser.add_argument(
        "--urdf", type=Path, help="expanded URDF; default: current package xacro"
    )
    parser.add_argument("--repeat-slowest", type=int, default=3)
    args = parser.parse_args(rospy.myargv()[1:])
    if args.repeat_slowest < 0:
        parser.error("--repeat-slowest must be nonnegative")
    meta = yaml.safe_load(args.csv.with_suffix(".yaml").read_text())
    with args.csv.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        parser.error("CSV has no samples")
    package = Path(rospkg.RosPack().get_path("gimbalrotor"))
    urdf = (
        args.urdf.read_text()
        if args.urdf
        else subprocess.check_output(
            [
                "xacro",
                str(package / "robots/quad_with_dual_arm/gimbalrotor.urdf.xacro"),
            ],
            text=True,
        )
    )
    inputs, samples = load_samples(
        args.bag, rows, args.namespace.rstrip("/"), meta["params"]["hook_contact"]
    )
    args.out_dir.mkdir(parents=True, exist_ok=True)
    f, timer, heartbeat = make_follower(urdf, meta), QPTimer(), Heartbeat()
    heartbeat.thread.start()
    # Logging is suppressed locally: no ROS master is needed, and console output
    # is excluded from the measured control cycle.
    results, slowest = [], None
    try:
        with patch.object(proxsuite.proxqp.dense, "QP", timer.create), patch.object(
            rospy, "logwarn_throttle"
        ), patch.object(rospy, "loginfo_throttle"):
            for i, (row, sample, input_time) in enumerate(zip(rows, samples, inputs)):
                if i:
                    restore_command(f, rows[i - 1], sample)
                command_error = (
                    0.0
                    if not i
                    else abs(float(rows[i - 1]["ik_angle"]) - f.f.tip_angle)
                )
                set_sample(f, sample)
                goal, angle = np.array(
                    [float(row["goal_u"]), float(row["goal_z"])]
                ), float(row["goal_angle"])
                # Save all state required to repeat a slow cycle independently.
                state = dict(
                    x=f.x.copy(),
                    tip=f.tip.copy(),
                    angle=f.angle,
                    last_step=f.last_step.copy(),
                    cog_prev=copy.deepcopy(f.cog_prev),
                    hand_feedback=copy.deepcopy(f.hand_feedback),
                )
                result = measure_step(f, goal, angle, timer, heartbeat)
                result.update(
                    sample=i,
                    input_t=input_time,
                    recorded_t=float(row["t"]),
                    target=int(row["index"]),
                    phase=row["phase"],
                    recorded_gap_ms=1000 * (float(row["t"]) - input_time),
                    reconstructed_angle_error=command_error,
                    input_joint_age_ms=1000
                    * (input_time - sample["stamps"]["/joint_states"]),
                )
                results.append(result)
                if slowest is None or result["wall_ms"] > slowest[0]:
                    slowest = (result["wall_ms"], i, state, goal, angle)
                if i % 250 == 0 or result["wall_ms"] > 250:
                    print(
                        f"sample {i}/{len(rows)} t={input_time:.3f} target={row['index']} "
                        f"step={result['wall_ms']:.1f} ms QP={result['qp_ms']:.1f} ms "
                        f"iterations={result['qp_iterations_max']}",
                        flush=True,
                    )
            repeats = []
            _, index, state, goal, angle = slowest
            for _ in range(args.repeat_slowest):
                set_sample(f, samples[index])
                for key, value in state.items():
                    setattr(f, key, copy.deepcopy(value))
                f.f = f.ik.features(f.x)
                repeats.append(measure_step(f, goal, angle, timer, heartbeat))
    finally:
        heartbeat.stop.set()
        heartbeat.thread.join()
    with (args.out_dir / "timing.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    groups = {}
    for target in sorted(set(r["target"] for r in results)):
        subset = [r for r in results if r["target"] == target]
        times = np.array([r["wall_ms"] for r in subset])
        groups[str(target)] = dict(
            samples=len(times),
            median_ms=float(np.median(times)),
            p95_ms=float(np.percentile(times, 95)),
            max_ms=float(times.max()),
            over_20ms=int(sum(times > 20)),
            over_250ms=int(sum(times > 250)),
        )
    summary = dict(
        bag=str(args.bag.resolve()),
        csv=str(args.csv.resolve()),
        model="current URDF" if not args.urdf else str(args.urdf),
        method=__doc__,
        targets=groups,
        slowest=sorted(results, key=lambda r: r["wall_ms"], reverse=True)[:10],
        slowest_repeats=repeats,
    )
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(
        json.dumps(
            dict(targets=groups, slowest=summary["slowest"][0], repeats=repeats),
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
