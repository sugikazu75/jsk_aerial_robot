#!/usr/bin/env python3
"""Offline workspace scan and command-path validation for the hand accuracy test.

No ROS master, publisher, service, or robot interface is used. Geometry checks
use the current robot collision meshes (convex hulls and swept rotor cylinders),
both cylindrical and square bars, posts, and floor. The intentional hook/bar
contact is the only environment exemption. Results describe the tested model
and initial conditions, not a guarantee for unmodeled obstacles or dynamics.
"""
import argparse
import copy
import csv
import json
import itertools
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace
from unittest.mock import patch

import coal
import numpy as np
import pinocchio as pin
import proxsuite
import rospkg
import rospy
from scipy.optimize import least_squares
import yaml

from benchmark_hand_ik import make_follower, QPTimer
from gimbalrotor.hanging_ik import wrap
from gimbalrotor.perching_model import (
    Robot,
    Statics,
    StaticsLimits,
    HOOK,
    FRONT_TIP,
    HOOK_OFFSET,
)


class GeometryCheck:
    def __init__(self, ik, scene):
        self.ik = ik
        tx, ty, yaw = scene["task_frame"]
        rotation = pin.rpy.rpyToMatrix(0.0, 0.0, yaw)
        center = rotation @ np.array([scene["bar_x"], 0.0, scene["bar_z"]]) + [
            tx,
            ty,
            0.0,
        ]
        self.environment = [
            (
                "bar_cylinder",
                coal.Cylinder(scene["bar_radius"], 1.2),
                coal.Transform3s(
                    rotation @ pin.rpy.rpyToMatrix(np.pi / 2, 0.0, 0.0), center
                ),
            ),
            (
                "bar_square",
                coal.Box(0.05, 1.2, 0.05),
                coal.Transform3s(rotation, center),
            ),
            (
                "floor",
                coal.Box(4.0, 3.0, 0.01),
                coal.Transform3s(np.eye(3), np.array([tx, ty, -0.005])),
            ),
        ]
        for side in [-1.0, 1.0]:
            position = rotation @ np.array(
                [scene["bar_x"], side * 0.62, scene["bar_z"] / 2]
            ) + [tx, ty, 0.0]
            self.environment.append(
                (
                    "post",
                    coal.Box(0.04, 0.04, scene["bar_z"] + 2 * scene["bar_radius"]),
                    coal.Transform3s(rotation, position),
                )
            )
        self.request = coal.DistanceRequest()
        self.request.enable_signed_distance = True
        self.links = [
            ik.model.frames[obj.parentFrame].name for obj in ik.geom.geometryObjects
        ]

    def distances(self, x, configuration=None):
        ik = self.ik
        pin.updateGeometryPlacements(
            ik.model,
            ik.data,
            ik.geom,
            ik.gdata,
            ik.q(x) if configuration is None else configuration,
        )
        minimum = dict(scene=1e9, body_bar=1e9, work_bar=1e9, floor=1e9, self=1e9)
        closest = {}
        for i, obj in enumerate(ik.geom.geometryObjects):
            placement = ik.gdata.oMg[i]
            transform = coal.Transform3s(placement.rotation, placement.translation)
            link = self.links[i]
            for name, shape, pose in self.environment:
                if link == "front_arm_hook" and name.startswith("bar"):
                    continue
                distance = float(
                    coal.distance(
                        obj.geometry,
                        transform,
                        shape,
                        pose,
                        self.request,
                        coal.DistanceResult(),
                    )
                )
                keys = ["scene"]
                if name.startswith("bar"):
                    if "arm" not in link:
                        keys.append("body_bar")
                    elif link.startswith("back_arm"):
                        keys.append("work_bar")
                if name == "floor":
                    keys.append("floor")
                for key in keys:
                    if distance < minimum[key]:
                        minimum[key], closest[key] = distance, [link, name]
        for i, pair in enumerate(ik.geom.collisionPairs):
            a, b = pair.first, pair.second
            pa, pb = ik.gdata.oMg[a], ik.gdata.oMg[b]
            distance = float(
                coal.distance(
                    ik.geom.geometryObjects[a].geometry,
                    coal.Transform3s(pa.rotation, pa.translation),
                    ik.geom.geometryObjects[b].geometry,
                    coal.Transform3s(pb.rotation, pb.translation),
                    self.request,
                    coal.DistanceResult(),
                )
            )
            if distance < minimum["self"]:
                minimum["self"], closest["self"] = distance, list(ik.pair_links[i])
        return minimum, closest


def arm_condition(ik, x):
    """Task Jacobian with direction converted to a 0.2 m characteristic length."""
    f = ik.features(x)
    jac = ik.jacobian(
        x, f, mask=np.r_[np.zeros(6, dtype=bool), np.ones(3, dtype=bool)]
    )[4:7, 6:9].copy()
    jac[2] *= 0.2
    singular = np.linalg.svd(jac, compute_uv=False)
    return float(singular[-1]), float(singular[0] / max(singular[-1], 1e-12))


def grid_scan(f, checker, out):
    ik, initial = f.ik, f.x.copy()
    angle = ik.features(initial).tip_angle
    rows = []
    for z in np.arange(0.40, 0.801, 0.025):
        for world_x in np.arange(0.50, 0.726, 0.025):
            goal = ik.to_plane(np.array([world_x, ik.from_plane([0.0, 0.0])[1], z]))

            def residual(joints):
                x = initial.copy()
                x[6:] = joints
                feat = ik.features(x)
                return np.r_[feat.tip - goal, 0.2 * wrap(feat.tip_angle - angle)]

            fit = least_squares(
                residual,
                initial[6:],
                bounds=(ik.low[6:], ik.high[6:]),
                xtol=1e-10,
                ftol=1e-10,
                gtol=1e-10,
                max_nfev=80,
            )
            x = initial.copy()
            x[6:] = fit.x
            feat = ik.features(x)
            sigma, condition = arm_condition(ik, x)
            distances, closest = checker.distances(x)
            row = dict(
                x=float(world_x),
                z=float(z),
                error_mm=1000 * np.linalg.norm(feat.tip - goal),
                angle_error=abs(wrap(feat.tip_angle - angle)),
                sigma_min=sigma,
                condition=condition,
                joint_margin=float(
                    np.min(np.r_[x[6:] - ik.low[6:], ik.high[6:] - x[6:]])
                ),
                work_torque_ratio=float(np.max(np.abs(feat.torque) / ik.effort)),
                **distances
            )
            row["acceptable"] = int(
                row["error_mm"] < 1
                and row["angle_error"] < 0.01
                and sigma > 0.035
                and row["joint_margin"] > 0.15
                and row["work_torque_ratio"] < 0.6
                and row["scene"] > 0.015
                and row["self"] > 0.015
                and row["body_bar"] > 0.20
                and row["floor"] > 0.15
            )
            rows.append(row)
        print("grid z=%.3f complete" % z, flush=True)
    with (out / "workspace.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(
        "ACCEPTABLE",
        [
            dict(x=round(r["x"], 3), z=round(r["z"], 3), sigma=round(r["sigma_min"], 3))
            for r in rows
            if r["acceptable"]
        ],
        flush=True,
    )
    return rows


def simulate(urdf, meta, scene, targets, label, lag, perturb=None, contact=True):
    meta = copy.deepcopy(meta)
    meta["params"]["contact"] = contact
    f = make_follower(urdf, meta)
    if perturb is not None:
        q = np.array(meta["initial_configuration"])
        q[:3] += np.array(perturb.get("xyz", [0.0, 0.0, 0.0]))
        rotation = pin.Quaternion(q[3:7]).matrix() @ pin.rpy.rpyToMatrix(
            *perturb.get("rpy", [0.0, 0.0, 0.0])
        )
        q[3:7] = pin.Quaternion(rotation).coeffs()
        # Change the supporting-arm angles so the original hook seat and its
        # in-plane direction remain fixed while the body pose is perturbed.
        hook_target = f.f.hook.copy()
        hook_angle = f.f.hook_angle

        def hook_residual(joints):
            candidate = q.copy()
            candidate[f.ik.idx_q[:3]] = joints
            pin.framesForwardKinematics(f.ik.model, f.ik.data, candidate)
            hook = f.ik.data.oMf[f.ik.hook_frame]
            return np.r_[
                f.ik.to_plane(hook.act(f.ik.hook_offset)) - hook_target,
                0.2 * wrap(f.ik.plane_angle(hook.rotation[:, 0]) - hook_angle),
            ]

        fit = least_squares(
            hook_residual,
            q[f.ik.idx_q[:3]],
            bounds=(
                f.ik.model.lowerPositionLimit[f.ik.idx_q[:3]] + f.p["joint_margin"],
                f.ik.model.upperPositionLimit[f.ik.idx_q[:3]] - f.p["joint_margin"],
            ),
            xtol=1e-12,
            ftol=1e-12,
            gtol=1e-12,
        )
        if np.linalg.norm(fit.fun) > 1e-5:
            raise RuntimeError("could not retain hook seat")
        q[f.ik.idx_q[:3]] = fit.x
        meta["initial_configuration"] = q.tolist()
        f = make_follower(urdf, meta)
    checker = GeometryCheck(f.ik, scene)
    measured = f.ik.q(f.x)
    initial_x = f.x.copy()
    initial_tip = f.f.tip.copy()
    initial_angle = f.f.tip_angle
    # Fit the loaded supporting-arm torque offset to the recorded initial QP.
    # Keeping body/support still is required, rather than assuming extra torque reserve.
    force = (
        np.array(meta.get("validation_force_world", [0.0, 0.0, 8.43]))
        if contact
        else np.zeros(3)
    )
    limits = np.r_[f.ik.front_effort, f.ik.effort]
    f.ik.support_force_world = force
    baseline = f.ik.features(f.x)
    initial_tau = (
        np.array(
            meta.get("validation_tau", np.r_[baseline.support_torque, baseline.torque])
        )
        if contact
        else np.r_[baseline.support_torque, baseline.torque]
    )
    offset = initial_tau - np.r_[baseline.support_torque, baseline.torque]
    timer = QPTimer()
    records = []
    phases = []
    start_world = f.ik.from_plane(initial_tip)
    sequence = [list(t) for t in targets] + [
        [float(start_world[0]), float(start_world[2])]
    ]
    dt = f.dt
    with patch.object(proxsuite.proxqp.dense, "QP", timer.create), patch.object(
        rospy, "logwarn_throttle"
    ), patch.object(rospy, "loginfo_throttle"):
        for index, target in enumerate(sequence):
            point = f.ik.from_plane(np.zeros(2))
            point[0], point[2] = target
            goal = f.ik.to_plane(point)
            converged_since = None
            converged = False
            # Include 0.5 s continuously settled plus 0.5 s holding. The main
            # test's extra stationary recording time does not change the path.
            for cycle in range(int(15 / dt)):
                q = measured.copy()
                f.measured_configuration = lambda: q.copy()
                measured_x = f.x.copy()
                measured_x[6:] = q[f.ik.idx_q[3:]]
                f.ik.support_force_world = force
                measured_features = f.ik.features(measured_x)
                tau = (
                    np.r_[measured_features.support_torque, measured_features.torque]
                    + offset
                )
                # Feed world force through the same contact-frame transform as the node.
                pin.framesForwardKinematics(f.ik.model, f.ik.data, q)
                frame = (
                    f.ik.data.oMf[f.ik.hook_frame].rotation
                    @ pin.Quaternion(np.array(f.contact_quaternion)).matrix()
                )
                local = frame.T @ force
                f.contact_feedback = (
                    SimpleNamespace(get=lambda *a: (local, tau, limits))
                    if contact
                    else None
                )
                timer.calls.clear()
                start = time.perf_counter()
                f.step(goal, initial_angle)
                wall = 1000 * (time.perf_counter() - start)
                command = f.ik.q(f.x)
                measured = pin.interpolate(
                    f.ik.model,
                    measured,
                    command,
                    1.0 if lag == 0 else -np.expm1(-dt / lag),
                )
                m = f.ik.measure(measured)
                error = float(np.linalg.norm(m["tip"] - goal))
                angle_error = abs(wrap(m["tip_angle"] - initial_angle))
                if (
                    error < 0.005
                    and angle_error < 0.03
                    and f.reached(goal, initial_angle)
                ):
                    if converged_since is None:
                        converged_since = cycle * dt
                    converged = cycle * dt - converged_since >= 0.5
                else:
                    converged_since = None
                sigma, condition = arm_condition(f.ik, f.x)
                record = dict(
                    scenario=label,
                    target=index,
                    cycle=cycle,
                    error_mm=1000 * error,
                    angle_error=angle_error,
                    wall_ms=wall,
                    qp_max_ms=max((v["wall_ms"] for v in timer.calls), default=0),
                    qp_failed=sum("SOLVED" not in v["status"] for v in timer.calls),
                    hook_soft=int(f.result.hook_soft),
                    work_only=int(f.result.work_only),
                    body_shift_mm=1000 * np.linalg.norm(f.x[:2] - initial_x[:2]),
                    support_shift=float(np.max(np.abs(f.x[3:6] - initial_x[3:6]))),
                    sigma_min=sigma,
                    condition=condition,
                    work_torque_ratio=float(np.max(np.abs(tau[3:]) / limits[3:])),
                    support_torque_ratio=float(np.max(np.abs(tau[:3]) / limits[:3])),
                    hook_error_mm=1000 * f.result.hook_error,
                )
                record.update({"p_" + str(k): float(v) for k, v in enumerate(f.x)})
                record.update(
                    {
                        "tip_" + axis: float(value)
                        for axis, value in zip("xyz", m["tip_world"])
                    }
                )
                distances, closest = checker.distances(f.x)
                record.update(distances)
                record["closest_self"] = "/".join(closest["self"])
                record["closest_scene"] = "/".join(closest["scene"])
                records.append(record)
                if converged and cycle * dt - converged_since >= 1.0:
                    break
            phases.append(
                dict(
                    target=index,
                    world=target,
                    converged=converged,
                    duration=(cycle + 1) * dt,
                    final_error_mm=1000 * error,
                )
            )
            print(label, phases[-1], flush=True)
    distances = [r for r in records if "scene" in r]
    summary = dict(
        label=label,
        lag=lag,
        contact=contact,
        perturb=perturb,
        phases=phases,
        cycles=len(records),
        max_wall_ms=max(r["wall_ms"] for r in records),
        p95_wall_ms=float(np.percentile([r["wall_ms"] for r in records], 95)),
        qp_failed=sum(r["qp_failed"] for r in records),
        hook_soft=sum(r["hook_soft"] for r in records),
        work_only_fraction=float(np.mean([r["work_only"] for r in records])),
        max_body_shift_mm=max(r["body_shift_mm"] for r in records),
        max_support_shift=max(r["support_shift"] for r in records),
        min_sigma=min(r["sigma_min"] for r in records),
        max_work_torque_ratio=max(r["work_torque_ratio"] for r in records),
        max_support_torque_ratio=max(r["support_torque_ratio"] for r in records),
        min_clearances={
            key: min(r[key] for r in distances)
            for key in ["scene", "body_bar", "work_bar", "floor", "self"]
        },
    )
    return records, summary


def static_audit(urdf, meta, scene, path, out):
    """Independent equilibrium QP, including load redistribution and gimbal tilt."""
    f = make_follower(urdf, meta)
    checker = GeometryCheck(f.ik, scene)
    robot = Robot(urdf, None, 0.0)
    contact = pin.SE3(
        pin.Quaternion(np.array([1.0, 0.0, 0.0, 0.0])).matrix(), HOOK_OFFSET
    )
    limits = StaticsLimits(
        min_up=0.25 * robot.mass * 9.81 / 4,
        effort={name: 0.5 * value for name, value in robot.effort.items()},
    )
    statics = Statics(robot, {HOOK: (FRONT_TIP, contact)}, limits)
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    selected = list(range(0, len(rows), 10))
    if selected[-1] != len(rows) - 1:
        selected.append(len(rows) - 1)
    records = []
    warm = None
    for index in selected:
        row = rows[index]
        p = np.array([float(row["p_" + str(k)]) for k in range(9)])
        q = f.ik.q(p)
        x = np.r_[q[:3], pin.log3(pin.Quaternion(q[3:7]).matrix()), q[f.ik.idx_q]]
        solved = statics.solve(x, hook=scene["friction"], warm_start=warm)
        warm = solved["q"]
        ratio = {n: abs(v) / limits.effort[n] for n, v in solved["effort"].items()}
        clearances, closest = checker.distances(p, solved["q"])
        record = dict(
            sample=index,
            target=int(row["target"]),
            solved=solved["solved"],
            thrust_sum=float(sum(solved["thrust"])),
            force_z=float(solved["hook"][2]),
            work_torque_ratio=max(
                (v for n, v in ratio.items() if n.startswith("back_arm")), default=0.0
            ),
            support_torque_ratio=max(
                (v for n, v in ratio.items() if n.startswith("front_arm")), default=0.0
            ),
            gimbal_max=max(abs(solved["q"][robot.idx_q[g[0]]]) for g in robot.gimbals),
            **clearances
        )
        records.append(record)
    with (out / "statics.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    summary = dict(
        samples=len(records),
        failures=sum(not r["solved"] for r in records),
        max_work_torque_ratio=max(r["work_torque_ratio"] for r in records),
        max_support_torque_ratio=max(r["support_torque_ratio"] for r in records),
        max_gimbal_angle=max(r["gimbal_max"] for r in records),
        contact_force_z_range=[
            min(r["force_z"] for r in records),
            max(r["force_z"] for r in records),
        ],
        min_clearances={
            key: min(r[key] for r in records)
            for key in ["scene", "body_bar", "work_bar", "floor", "self"]
        },
    )
    (out / "statics.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("STATICS", json.dumps(summary), flush=True)


def audit_measured_paths(urdf, meta, scene, directory, out):
    """Check lagged joint paths and their midpoints independently of commands."""
    summaries = json.loads((directory / "validation.json").read_text())["scenarios"]
    results = []
    for summary in summaries:
        with (directory / (summary["label"] + ".csv")).open() as stream:
            rows = list(csv.DictReader(stream))
        run_meta = copy.deepcopy(meta)
        q = np.array(meta["initial_configuration"])
        perturb = summary["perturb"] or {}
        q[:3] += perturb.get("xyz", [0.0, 0.0, 0.0])
        rotation = pin.Quaternion(q[3:7]).matrix() @ pin.rpy.rpyToMatrix(
            *perturb.get("rpy", [0.0, 0.0, 0.0])
        )
        q[3:7] = pin.Quaternion(rotation).coeffs()
        if summary["label"] == "nominal_plan":
            package = Path(rospkg.RosPack().get_path("gimbalrotor"))
            path = meta["trajectory_file"].replace(
                "package://gimbalrotor/", str(package) + "/"
            )
            plan = json.loads(Path(path).read_text())
            frame = plan["frames"][meta["start_frame"]]
            q[:7] = frame["root"]
            model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
            for name, value in zip(plan["joint_names"], frame["joints"]):
                q[model.joints[model.getJointId(name)].idx_q] = value
        # Accepted command paths hold the supporting arm still. Its first
        # command therefore also supplies the fitted initial support posture.
        model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
        support_indices = [
            model.joints[model.getJointId("front_arm_joint" + str(k))].idx_q
            for k in range(1, 4)
        ]
        q[support_indices] = [float(rows[0]["p_" + str(k)]) for k in range(3, 6)]
        run_meta["initial_configuration"] = q.tolist()
        f = make_follower(urdf, run_meta)
        measured = q.copy()
        checker = GeometryCheck(f.ik, scene)
        minimum = {
            key: 1e9 for key in ["scene", "body_bar", "work_bar", "floor", "self"]
        }
        max_advance = 0.0
        previous = q.copy()
        for row in rows:
            p = np.array([float(row["p_" + str(k)]) for k in range(9)])
            command = f.ik.q(p)
            lag = summary["lag"]
            measured = pin.interpolate(
                f.ik.model,
                measured,
                command,
                1.0 if lag == 0 else -np.expm1(-f.dt / lag),
            )
            for configuration in [
                pin.interpolate(f.ik.model, previous, measured, 0.5),
                measured,
            ]:
                distances, _ = checker.distances(p, configuration)
                for key, value in distances.items():
                    minimum[key] = min(minimum[key], value)
            max_advance = max(
                max_advance,
                float(np.sum(np.abs(measured[f.ik.idx_q] - previous[f.ik.idx_q]))),
            )
            previous = measured.copy()
        result = dict(
            label=summary["label"],
            samples=2 * len(rows),
            min_clearances=minimum,
            max_sum_joint_increment=max_advance,
        )
        results.append(result)
        (out / "measured_path_audit.json").write_text(
            json.dumps(results, indent=2) + "\n"
        )
        print("MEASURED", json.dumps(result), flush=True)


def audit_unhook(urdf, meta, scene, path, out):
    """Check non-contact geometry through the plan return and reverse approach."""
    package = Path(rospkg.RosPack().get_path("gimbalrotor"))
    filename = meta["trajectory_file"].replace(
        "package://gimbalrotor/", str(package) + "/"
    )
    plan = json.loads(Path(filename).read_text())
    f = make_follower(urdf, meta)
    checker = GeometryCheck(f.ik, scene)
    with path.open() as stream:
        last = list(csv.DictReader(stream))[-1]
    p = np.array([float(last["p_" + str(k)]) for k in range(9)])
    previous = f.ik.q(p)
    first = meta["start_frame"]
    end = max(0, first - round(meta["params"]["approach_window"] / plan["dt"]))
    minimum = {key: 1e9 for key in ["scene", "body_bar", "work_bar", "floor", "self"]}
    samples = 0
    for index in range(first, end - 1, -1):
        frame = plan["frames"][index]
        target = previous.copy()
        target[:7] = frame["root"]
        for name, value in zip(plan["joint_names"], frame["joints"]):
            joint = f.ik.model.joints[f.ik.model.getJointId(name)]
            target[joint.idx_q] = value
        for u in np.linspace(0.0, 1.0, 6):
            q = pin.interpolate(f.ik.model, previous, target, float(u))
            distances, _ = checker.distances(p, q)
            for key, value in distances.items():
                minimum[key] = min(minimum[key], value)
            samples += 1
        previous = target
    result = dict(
        samples=samples,
        frame_range=[first, end],
        min_clearances=minimum,
        contact_exemption="hook/bar remains exempt; hook seating/exit contact dynamics not certified",
    )
    (out / "unhook_audit.json").write_text(json.dumps(result, indent=2) + "\n")
    print("UNHOOK", json.dumps(result), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metadata", type=Path, required=True)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--grid", action="store_true")
    parser.add_argument(
        "--unhook-path", type=Path, help="audit nominal unhook after a saved path"
    )
    parser.add_argument(
        "--audit-results",
        type=Path,
        help="check lagged joint paths from a completed validation directory",
    )
    parser.add_argument("--scenarios", choices=["nominal", "all"], default="nominal")
    parser.add_argument("--only", nargs="+", help="run only these scenario labels")
    parser.add_argument(
        "--static-path",
        type=Path,
        help="audit a saved scenario CSV instead of simulating",
    )
    args = parser.parse_args()
    package = Path(rospkg.RosPack().get_path("gimbalrotor"))
    meta = yaml.safe_load(args.metadata.read_text())
    scene = yaml.safe_load(
        (package / "config/quad_with_dual_arm/perching_motion.yaml").read_text()
    )
    urdf = subprocess.check_output(
        ["xacro", str(package / "robots/quad_with_dual_arm/gimbalrotor.urdf.xacro")],
        text=True,
    )
    # QP feedback at test initialization. The CSV stores the raw contact-frame
    # force; rotate it through the measured hook pose before freezing it in world.
    with args.metadata.with_suffix(".csv").open() as stream:
        first = next(csv.DictReader(stream))
    f = make_follower(urdf, meta)
    local_force = np.array([float(first["contact_f" + axis]) for axis in "xyz"])
    meta["validation_force_world"] = f.ik.contact_force_world(
        np.array(meta["initial_configuration"]), local_force, f.contact_quaternion
    ).tolist()
    meta["validation_tau"] = [float(first["tau_" + n]) for n in f.ik.joint_names]
    args.out_dir.mkdir(parents=True, exist_ok=True)
    if args.unhook_path:
        audit_unhook(urdf, meta, scene, args.unhook_path, args.out_dir)
        return
    if args.audit_results:
        audit_measured_paths(urdf, meta, scene, args.audit_results, args.out_dir)
        return
    if args.static_path:
        static_audit(urdf, meta, scene, args.static_path, args.out_dir)
        return
    if args.grid:
        grid_scan(f, GeometryCheck(f.ik, scene), args.out_dir)
    config = yaml.safe_load(args.config.read_text()) if args.config else meta["params"]
    scenarios = [
        ("measured_ideal", 0.0, None, True),
        ("measured_lag100ms", 0.1, None, True),
    ]
    if args.scenarios == "all":
        scenarios += [
            ("hover_lag100ms", 0.1, None, False),
            ("measured_lag300ms", 0.3, None, True),
            ("shift_x_plus10mm", 0.1, dict(xyz=[0.01, 0.0, 0.0]), True),
            ("shift_x_minus10mm", 0.1, dict(xyz=[-0.01, 0.0, 0.0]), True),
            ("shift_z_plus10mm", 0.1, dict(xyz=[0.0, 0.0, 0.01]), True),
            ("shift_z_minus10mm", 0.1, dict(xyz=[0.0, 0.0, -0.01]), True),
            ("pitch_plus20mrad", 0.1, dict(rpy=[0.0, 0.02, 0.0]), True),
            ("pitch_minus20mrad", 0.1, dict(rpy=[0.0, -0.02, 0.0]), True),
        ]
        for dx, dz, pitch in itertools.product(
            [-0.01, 0.01], [-0.01, 0.01], [-0.02, 0.02]
        ):
            name = "corner_x%+d_z%+d_pitch%+d" % (
                round(dx * 1000),
                round(dz * 1000),
                round(pitch * 1000),
            )
            scenarios.append(
                (name, 0.1, dict(xyz=[dx, 0.0, dz], rpy=[0.0, pitch, 0.0]), True)
            )
        scenarios.append(("nominal_plan", 0.1, None, True))
    summaries = []
    for name, lag, perturb, contact in scenarios:
        if args.only and name not in args.only:
            continue
        run_meta = copy.deepcopy(meta)
        if name == "nominal_plan":
            trajectory = meta["trajectory_file"].replace(
                "package://gimbalrotor/", str(package) + "/"
            )
            plan = json.loads(Path(trajectory).read_text())
            frame = plan["frames"][meta["start_frame"]]
            q = np.array(meta["initial_configuration"])
            q[:7] = frame["root"]
            for joint, value in zip(plan["joint_names"], frame["joints"]):
                j = f.ik.model.joints[f.ik.model.getJointId(joint)]
                q[j.idx_q] = value
            run_meta["initial_configuration"] = q.tolist()
        records, summary = simulate(
            urdf, run_meta, scene, config["targets"], name, lag, perturb, contact
        )
        keys = list(dict.fromkeys(k for r in records for k in r))
        with (args.out_dir / (name + ".csv")).open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(records)
        summaries.append(summary)
        (args.out_dir / "validation.json").write_text(
            json.dumps(dict(targets=config["targets"], scenarios=summaries), indent=2)
            + "\n"
        )
        print("SUMMARY", json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
