"""Whole-body IK of gimbalrotor quad_with_dual_arm hanging from a bar by the hook of its front arm: the
hand of the rear arm is moved freely while the hook stays on the bar, the body and the front arm
moving slowly when needed. Hand prediction uses the measured body pose and commanded working-arm
angles; actual encoders are used for initialization, torque feedback and evaluation, without hand mocap.

Planar: all the arm joints are pitch joints, so the arms move in the vertical plane through the root
along the heading of the body (the plane of the arms). The variables p (9) are

  p[0]    the root along the heading, from where it was at the start [m]
  p[1]    the root height (world z) [m]
  p[2]    the body pitch [rad]
  p[3:6]  the front arm joints, p[6:9] the rear arm joints [rad]

The yaw, the lateral position of the root and the gimbals stay as they were at the start, the roll at its measured initial value.
Points in the plane are (u, z): u along the heading from the start root, z the world height; angles
in the plane are atan2(z, u) of a direction.

Each iteration is one QP (ProxQP) on the step dp:

  hook       the hook point stays where it was at the start (on the bar)            equality
  hook angle the last link of the front arm keeps its angle (the hook seat on the bar)  weight_hook_angle
  com        the CoM right below the hook point, so that the bar carries the weight     weight_com
             with little moment for the rotors
  tip        the rear hand on its target (u, z)                                        weight_tip
  direction  the last link of the rear arm at the target angle (if given)              weight_direction
  attitude   the body pitch back to its reference                                       weight_attitude
  damping    small steps (the redundancy goes where the posture changes least)          damping

subject to the joint limits (joint_margin inside those of the URDF), the pitch within max_pitch of
its reference, the step bounds given (the speed of each variable over one control period) and the
static torques of both arms within the smaller of max_effort_ratio times URDF effort limits and
live QP limits. Supporting-arm torque uses the current QP contact force, held fixed in world axes
within each solve; working-arm torque assumes the hand is free. Near saturation the signed torque
may not increase. A nonlinear post-check backtracks a step that violates these local predictions.
Force redistribution by the live whole-body allocator is not predicted by this IK. The robot against itself
(the convex hulls of the meshes, the propellers as the cylinders they sweep, collision_margin apart;
the scene is not checked), once per call: a step that brings two links into collision that were not
is cut to a half, a quarter, or dropped.

The hook is kept by an equality: a target out of reach does not pull the hook off the bar, the hand
stops at the closest point it gets to. If the equality cannot be met (at the joint limits), the hook
falls back to a residual of weight_hook.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from xml.etree import ElementTree

import numpy as np
import pinocchio as pin
from aerial_motion_planning.ik import IKProblem, prepare_collision_geometry


FRONT_JOINTS = ("front_arm_joint1", "front_arm_joint2", "front_arm_joint3")
REAR_JOINTS = ("back_arm_joint1", "back_arm_joint2", "back_arm_joint3")


@dataclass
class HangingIKConfig:
    hook_link: str = "front_arm_end_effector"  # the hook point is fixed in this link
    hook_offset: tuple = (0.0443, 0.0, -0.0420)  # [m] (HOOK_OFFSET of plan_perching_motion.py)
    tip_link: str = "back_arm_end_effector"  # the hand; its x axis is its direction
    front_joints: tuple = FRONT_JOINTS
    rear_joints: tuple = REAR_JOINTS
    joint_margin: float = 0.05  # [rad] inside the joint limits of the URDF
    pitch_reference: float = 0.0  # [rad]
    max_pitch: float = 0.3  # [rad] from the reference
    max_effort_ratio: float = 0.5  # of the URDF effort limits (all six arm joints)
    weight_hook: float = 100.0  # per m (only if the equality fails)
    weight_hook_angle: float = 10.0  # per rad
    weight_com: float = 0.0  # per m
    weight_tip: float = 10.0  # per m
    weight_direction: float = 1.0  # per rad
    weight_attitude: float = 1.0  # per rad
    prefer_work_arm: bool = True  # keep body/support commands fixed while the work arm can progress
    step_change_damping: float = 3.0  # penalize changes in consecutive command increments
    body_damping: float = 3.0  # step penalty for root translation/pitch: prefer the working arm
    support_joint_range: float = 0.1  # [rad] maximum excursion from the initial support posture
    weight_support_posture: float = 1.0
    support_damping: float = 3.0  # step penalty for supporting-arm motion
    torque_saturation_ratio: float = 0.9  # above this fraction, do not increase signed joint torque
    damping: float = 1.5  # per m or rad of the step
    max_tip_error: float = 0.05  # [m] the tip error is clipped to this in the residual
    check_collision: bool = True
    collision_margin: float = 0.01  # [m]


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class Features:
    """The task quantities at a posture: points (u, z) and angles in the plane, the rear arm torques."""

    hook: np.ndarray
    hook_angle: float
    com: np.ndarray
    tip: np.ndarray
    tip_angle: float
    torque: np.ndarray  # static torques of the rear arm joints [Nm]
    support_torque: np.ndarray  # gravity minus current contact-force moment, support joints [Nm]

    def vector(self):
        return np.concatenate(
            [self.hook, [self.hook_angle, self.com[0]], self.tip, [self.tip_angle], self.torque, self.support_torque]
        )

    ANGLES = (2, 6)  # elements of vector() that are angles


@dataclass
class Result:
    p: np.ndarray
    features: Features
    hook_error: float = 0.0  # [m]
    tip_error: float = 0.0  # [m]
    angle_error: float = 0.0  # [rad] of the hand direction (0 if not tracked)
    hook_soft: bool = False  # the hook equality could not be met
    predicted_torque: np.ndarray | None = None  # support then work; frozen-contact-force prediction
    torque_saturated: np.ndarray | None = None
    work_only: bool = False  # the body/support reference was held for this IK step
    torque_blocked: bool = False  # a step was backtracked by the torque/contact checks
    blocked: list = field(default_factory=list)  # link pairs that stopped a step


class HangingIK:
    def __init__(self, urdf, config=None):
        self.config = config or HangingIKConfig()
        c = self.config
        self.model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        self.mass = pin.computeTotalMass(self.model)
        tree = ElementTree.fromstring(urdf)
        baselink = tree.find("baselink")
        if baselink is None:
            raise RuntimeError("the URDF has no <baselink name=...>")
        self.baselink = self.model.getFrameId(baselink.get("name"))
        self.hook_frame = self.model.getFrameId(c.hook_link)
        self.tip_frame = self.model.getFrameId(c.tip_link)
        self.hook_offset = np.asarray(c.hook_offset, float)
        self.joint_names = list(c.front_joints) + list(c.rear_joints)
        joints = [self.model.joints[self.model.getJointId(n)] for n in self.joint_names]
        self.idx_q = [j.idx_q for j in joints]
        rear_v = [j.idx_v for j in joints[3:]]
        self.rear_v = rear_v
        self.front_v = [j.idx_v for j in joints[:3]]
        self.front_effort = c.max_effort_ratio * self.model.effortLimit[self.front_v]
        self.support_force_world = np.zeros(3)
        if not 0 < c.max_effort_ratio <= 1 or not 0 < c.torque_saturation_ratio <= 1:
            raise ValueError("effort and saturation ratios must be in (0, 1]")
        if min(c.body_damping, c.support_damping, c.damping, c.step_change_damping) < 0:
            raise ValueError("IK damping weights must be nonnegative")
        low = self.model.lowerPositionLimit[self.idx_q] + c.joint_margin
        high = self.model.upperPositionLimit[self.idx_q] - c.joint_margin
        self.low = np.concatenate([[-np.inf, -np.inf, c.pitch_reference - c.max_pitch], low])
        self.high = np.concatenate([[np.inf, np.inf, c.pitch_reference + c.max_pitch], high])
        self.effort = c.max_effort_ratio * self.model.effortLimit[rear_v]
        # the baselink in the root (fixed: it is on the root body)
        q = pin.neutral(self.model)
        pin.framesForwardKinematics(self.model, self.data, q)
        self.root_to_base = self.data.oMf[self.baselink].copy()
        self.geom = None
        if c.check_collision:
            self._build_collision(urdf, tree)
        self.template = None

    # --- collision (the robot with itself)
    def _build_collision(self, urdf, tree):
        geom = pin.buildGeomFromUrdfString(self.model, urdf, pin.GeometryType.COLLISION)
        thrust_frames = {f.name for f in self.model.frames if f.name.startswith("thrust")}
        prepare_collision_geometry(self.model, geom, thrust_frames, convex_meshes=True)
        adjacent = set()
        for joint in tree.findall("joint"):
            pair = (joint.find("parent").get("link"), joint.find("child").get("link"))
            adjacent |= {pair, pair[::-1]}
        links = [self.model.frames[o.parentFrame].name for o in geom.geometryObjects]
        bodies = [o.parentJoint for o in geom.geometryObjects]
        # only the pairs that the IK moves relative to each other: one of them on an arm
        arm_joints = {self.model.getJointId(n) for n in self.joint_names}

        def on_arm(joint):
            while joint > 0:
                if joint in arm_joints:
                    return True
                joint = self.model.parents[joint]
            return False

        self.pair_links = []
        for i in range(geom.ngeoms):
            for j in range(i + 1, geom.ngeoms):
                if (
                    bodies[i] != bodies[j]
                    and (links[i], links[j]) not in adjacent
                    and (on_arm(bodies[i]) or on_arm(bodies[j]))
                ):
                    geom.addCollisionPair(pin.CollisionPair(i, j))
                    self.pair_links.append((links[i], links[j]))
        self.geom = geom
        self.gdata = pin.GeometryData(geom)
        for request in self.gdata.collisionRequests:
            request.security_margin = self.config.collision_margin

    def collisions(self, p):
        """The link pairs in collision at p (empty without the collision check)."""
        if self.geom is None:
            return set()
        pin.computeCollisions(self.model, self.data, self.geom, self.gdata, self.q(p), False)
        return {self.pair_links[k] for k in range(len(self.pair_links)) if self.gdata.collisionResults[k].isCollision()}

    # --- the plane
    def configuration(self, base_position, base_quaternion, joints):
        """The configuration (pinocchio q) of the baselink pose (world; quaternion [x, y, z, w]) and the
        joint angles {name: angle} (those not given at 0)."""
        q = pin.neutral(self.model)
        for name, angle in joints.items():
            if not self.model.existJointName(name):
                continue
            joint = self.model.joints[self.model.getJointId(name)]
            if joint.nq == 1:
                q[joint.idx_q] = angle
            elif joint.nq == 2:  # continuous: cos, sin
                q[joint.idx_q : joint.idx_q + 2] = [math.cos(angle), math.sin(angle)]
        base = pin.XYZQUATToSE3(np.concatenate([base_position, base_quaternion]))
        q[:7] = pin.SE3ToXYZQUAT(base * self.root_to_base.inverse())
        return q

    def start(self, q):
        """Fix the plane, the hook point and the hook angle at the configuration q (hanging); its
        variables p."""
        root = pin.XYZQUATToSE3(q[:7])
        roll, pitch, yaw = pin.rpy.matrixToRpy(root.rotation)
        self.origin = root.translation.copy()
        self.roll = float(roll)
        self.yaw = float(yaw)
        self.heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        self.template = q.copy()
        p = np.concatenate([[0.0, self.origin[2], pitch], q[self.idx_q]])
        f = self.features(p)
        self.hook_target, self.hook_angle_target = f.hook.copy(), f.hook_angle
        self.pitch_target = float(pitch)
        self.support_reference = p[3:6].copy()
        if self.config.support_joint_range <= 0 or self.config.weight_support_posture < 0:
            raise ValueError("support range must be positive and posture weight nonnegative")
        self.low[3:6] = np.maximum(self.low[3:6], self.support_reference - self.config.support_joint_range)
        self.high[3:6] = np.minimum(self.high[3:6], self.support_reference + self.config.support_joint_range)
        if np.any(self.low[3:6] >= self.high[3:6]):
            raise ValueError("initial support posture is outside the joint limits")
        return p

    def q(self, p):
        q = self.template.copy()
        q[:3] = self.origin + p[0] * self.heading
        q[2] = p[1]
        q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(self.roll, p[2], self.yaw)).coeffs()
        q[self.idx_q] = p[3:]
        return q

    def to_plane(self, point):
        return np.array([(point - self.origin) @ self.heading, point[2]])

    def from_plane(self, uz):
        point = self.origin + uz[0] * self.heading
        point[2] = uz[1]
        return point

    def plane_angle(self, direction):
        return math.atan2(direction[2], direction @ self.heading)

    def direction(self, angle):
        """The world direction of an angle in the plane."""
        return math.cos(angle) * self.heading + np.array([0.0, 0.0, math.sin(angle)])

    def contact_force_world(self, q, local_force, contact_quaternion):
        """Rotate a QP contact-frame force into world axes using the measured configuration."""
        pin.framesForwardKinematics(self.model, self.data, q)
        rotation = pin.Quaternion(np.asarray(contact_quaternion, float)).matrix()
        return self.data.oMf[self.hook_frame].rotation @ rotation @ np.asarray(local_force, float)

    def _support_torque(self, q, gravity):
        """Supporting-arm torque at a fixed *world* contact force, including the contact offset.

        The rotors are on the root body, not downstream of these joints. The contact force is
        held constant within an IK solve; the live allocator must still enforce its own limits.
        """
        jac = pin.computeFrameJacobian(
            self.model, self.data, q, self.hook_frame, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        offset = self.data.oMf[self.hook_frame].rotation @ self.hook_offset
        point_jac = jac[:3] - pin.skew(offset) @ jac[3:]
        return gravity[self.front_v] - point_jac[:, self.front_v].T @ self.support_force_world

    def features(self, p):
        q = self.q(p)
        com = pin.centerOfMass(self.model, self.data, q)  # the kinematics too
        pin.updateFramePlacements(self.model, self.data)
        hook = self.data.oMf[self.hook_frame]
        tip = self.data.oMf[self.tip_frame]
        gravity = pin.computeGeneralizedGravity(self.model, self.data, q).copy()
        torque = gravity[self.rear_v]
        support_torque = self._support_torque(q, gravity)
        return Features(
            hook=self.to_plane(hook.act(self.hook_offset)),
            hook_angle=self.plane_angle(hook.rotation[:, 0]),
            com=self.to_plane(com),
            tip=self.to_plane(tip.translation),
            tip_angle=self.plane_angle(tip.rotation[:, 0]),
            torque=torque.copy(),
            support_torque=support_torque,
        )

    def measure(self, q):
        """The task quantities at a full configuration q (pinocchio; e.g. configuration() of the measured
        baselink pose and joint states), not restricted to the plane: the hand and the hook in the plane,
        their distance from the plane (lateral, along the left of the heading) and the body pitch."""
        com = pin.centerOfMass(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        hook = self.data.oMf[self.hook_frame]
        tip = self.data.oMf[self.tip_frame]
        base = self.data.oMf[self.baselink]
        left = np.array([-self.heading[1], self.heading[0], 0.0])
        hook_point = hook.act(self.hook_offset)
        return {
            "tip": self.to_plane(tip.translation),
            "tip_angle": self.plane_angle(tip.rotation[:, 0]),
            "tip_lateral": float((tip.translation - self.origin) @ left),
            "tip_world": tip.translation.copy(),
            "hook": self.to_plane(hook_point),
            "hook_lateral": float((hook_point - self.origin) @ left),
            "com": self.to_plane(com),
            "pitch": float(pin.rpy.matrixToRpy(base.rotation)[1]),
        }

    def jacobian(self, p, f0, eps=1e-6, mask=None):
        v0 = f0.vector()
        J = np.zeros((len(v0), len(p)))
        free = range(len(p)) if mask is None else np.flatnonzero(mask)
        for i in free:
            dp = p.copy()
            dp[i] += eps
            dv = self.features(dp).vector() - v0
            for k in Features.ANGLES:
                dv[k] = wrap(dv[k])
            J[:, i] = dv / eps
        return J

    def targets(self, p):
        """The CoG [m] and the baselink attitude (quaternion [x, y, z, w]) in the world, and the arm
        joint angles (self.joint_names) of p."""
        q = self.q(p)
        cog = pin.centerOfMass(self.model, self.data, q).copy()
        pin.updateFramePlacements(self.model, self.data)
        rot = pin.Quaternion(self.data.oMf[self.baselink].rotation).coeffs().copy()
        return cog, rot, p[3:].copy()

    # --- the IK
    def solve(self, p, tip, tip_angle=None, step=None, iterations=5, feedback=None, previous_step=None):
        """Increment a continuous command reference, optionally corrected by measured-state FK.

        feedback contains tip/tip_angle from measure(), the current support_force_world, and live
        QP joint_torque/joint_limits in joint_names order. This never changes the fixed hook target.
        step bounds the *total* command increment across all QP iterations.
        """
        c = self.config
        p0 = np.asarray(p, float)
        tip = np.asarray(tip, float)
        if previous_step is not None:
            previous_step = np.asarray(previous_step, float)
            if previous_step.shape != p0.shape or not np.all(np.isfinite(previous_step)):
                raise ValueError("previous IK increment has the wrong shape or is not finite")
        feedback = feedback or {}
        self.support_force_world = np.asarray(feedback.get("support_force_world", np.zeros(3)), float)
        initial = self.features(p0)
        # Correct the command-space prediction with actual body/working-arm FK. Keep the command
        # reference and hook target continuous: never reset start() to the measured state per cycle.
        tip_offset = np.asarray(feedback.get("tip", initial.tip), float) - initial.tip
        angle_offset = wrap(feedback.get("tip_angle", initial.tip_angle) - initial.tip_angle)
        initial_torque = np.r_[initial.support_torque, initial.torque]
        tau0 = np.asarray(feedback.get("joint_torque", initial_torque), float)
        tau_offset = tau0 - initial_torque
        model_limits = np.r_[self.front_effort, self.effort]
        limits = np.minimum(model_limits, feedback.get("joint_limits", model_limits))
        if not np.all(np.isfinite(limits)) or np.any(limits <= 0):
            raise ValueError("joint torque limits must be finite and positive")
        saturated = np.abs(tau0) >= c.torque_saturation_ratio * limits
        signs = np.sign(tau0)
        bounds = np.where(saturated, np.minimum(limits, np.abs(tau0)), limits)

        probe_mode = False

        def linearize(current):
            f = self.features(current)
            J = self.jacobian(current, f, mask=problem.mask)
            rows, rhs = [], []

            def task(weight, jac, error):
                rows.append(weight * np.atleast_2d(jac))
                rhs.append(weight * np.atleast_1d(error))

            support_jac = np.zeros((3, len(current)))
            support_jac[:, 3:6] = np.eye(3)
            task(c.weight_support_posture, support_jac, self.support_reference - current[3:6])
            task(c.weight_hook_angle, J[2], wrap(self.hook_angle_target - f.hook_angle))
            task(c.weight_com, J[3], self.hook_target[0] - f.com[0])
            tip_error = tip - (f.tip + tip_offset)
            norm = np.linalg.norm(tip_error)
            if norm > c.max_tip_error:
                tip_error *= c.max_tip_error / norm
            task(c.weight_tip, J[4:6], tip_error)
            if tip_angle is not None:
                task(c.weight_direction, J[6], wrap(tip_angle - f.tip_angle - angle_offset))
            attitude = np.zeros(len(p))
            attitude[2] = 1.0
            task(c.weight_attitude, attitude, self.pitch_target - current[2])
            damping = np.full(len(current), c.damping)
            damping[:3] = c.body_damping
            damping[3:6] = c.support_damping
            if not probe_mode:
                task(1.0, np.diag(damping), np.zeros(len(current)))
            if previous_step is not None and not probe_mode:
                # Penalize total per-cycle increment changes, not each internal QP iteration.
                task(c.step_change_damping, np.eye(len(current)), previous_step - (current - p0))
            A, b = np.vstack(rows), np.concatenate(rhs)

            # Gravity of the work arm and gravity/contact moment of the support arm. All six
            # joints use the same no-increase rule near their effective live torque limits.
            Jt = np.vstack([J[10:13], J[7:10]])
            tau = np.r_[f.support_torque, f.torque] + tau_offset
            C = np.vstack([-Jt, Jt, -signs[saturated, None] * Jt[saturated]])
            d = np.concatenate(
                [
                    np.minimum(tau - bounds, 0.0),
                    np.minimum(-bounds - tau, 0.0),
                    signs[saturated] * (tau[saturated] - tau0[saturated]),
                ]
            )
            hook_jac, hook_error = J[0:2], self.hook_target - f.hook
            G = A.T @ A + 1e-9 * np.eye(len(p))
            a = A.T @ b
            return G, a, C, d, hook_jac, -hook_error

        problem = IKProblem(
            None,
            self.low,
            self.high,
            contact_weight=c.weight_hook,
            linearize=linearize,
            collision=self.collisions if self.geom is not None else None,
        )
        work_only = False
        if c.prefer_work_arm:
            # Hierarchical preference: do not move the slower body/support arm merely because a
            # weighted objective can trade a small body displacement for a larger servo rotation.
            problem.mask = np.r_[np.zeros(6, dtype=bool), np.ones(3, dtype=bool)]
            trial, trial_soft, trial_blocked = problem.incremental(p0, step=step, iterations=iterations)

            def task_error(configuration):
                f = self.features(configuration)
                position = np.linalg.norm(tip - f.tip - tip_offset)
                angle = 0.0 if tip_angle is None else abs(wrap(tip_angle - f.tip_angle - angle_offset))
                metric = position**2 + (c.weight_direction / max(c.weight_tip, 1e-9) * angle)**2
                return position, angle, metric

            before = task_error(p0)
            after = task_error(trial)
            work_only = (after[0] <= 0.002 and after[1] <= 0.01) or after[2] < before[2] - 1e-10
            if not work_only:
                # A smoothed step can temporarily keep its old direction while decelerating.
                # That is not a reachability failure: probe the arm without motion penalties
                # before allowing the slower body/support reference to start moving.
                probe_mode = True
                probe, _, _ = problem.incremental(p0, iterations=max(3, iterations // 2))
                probe_mode = False
                reachable = task_error(probe)
                work_only = reachable[0] <= 0.002 and reachable[1] <= 0.01
            if work_only:
                p, hook_soft, blocked = trial, trial_soft, trial_blocked
            else:
                problem.mask = np.ones(len(p0), dtype=bool)
        if not work_only:
            p, hook_soft, blocked = problem.incremental(p0, step=step, iterations=iterations)
        # Check nonlinear joint torques too. Linear constraints alone can miss an increase.
        torque_blocked = False
        allowed_collisions = self.collisions(p0) if self.geom is not None else set()
        for scale in (1.0, 0.5, 0.25, 0.125, 0.0):
            candidate = p0 + scale * (p - p0)
            f = self.features(candidate)
            tau = np.r_[f.support_torque, f.torque] + tau_offset
            within = np.all(np.abs(tau) <= np.maximum(bounds, np.abs(tau0)) + 1e-6)
            not_increasing = np.all(signs[saturated] * (tau[saturated] - tau0[saturated]) <= 1e-6)
            collision_free = self.geom is None or not (self.collisions(candidate) - allowed_collisions)
            if within and not_increasing and collision_free:
                break
            torque_blocked = True
        p = candidate
        f = self.features(p)
        tip_error = float(np.linalg.norm(tip - f.tip - tip_offset))
        angle_error = abs(wrap(tip_angle - f.tip_angle - angle_offset)) if tip_angle is not None else 0.0
        return Result(
            p=p,
            features=f,
            hook_error=float(np.linalg.norm(self.hook_target - f.hook)),
            tip_error=tip_error,
            angle_error=angle_error,
            hook_soft=hook_soft,
            predicted_torque=np.r_[f.support_torque, f.torque] + tau_offset,
            torque_saturated=saturated.copy(),
            work_only=work_only,
            torque_blocked=torque_blocked,
            blocked=blocked,
        )
