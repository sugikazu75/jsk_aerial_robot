"""Relative mocap calibration, fixed encoder angles and known base-marker extrinsic.

T_base_marker = FK(q, delta_lengths) @ T_tip_marker.
Only the two proximal x lengths are identifiable separately from the marker
mount. Distal length error is absorbed into T_tip_marker; joint zeros are fixed.
"""
from dataclasses import dataclass
import xml.etree.ElementTree as ET
import numpy as np
import pinocchio as pin
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


BACK_ARM_JOINT1_MAX_RAD = 0.5


def check_back_arm_joint1(value):
    """Calibration-specific physical limit, also checked for measured feedback."""
    if not np.isfinite(value) or value > BACK_ARM_JOINT1_MAX_RAD:
        raise ValueError("back_arm_joint1 must be finite and <= 0.5 rad; stopped calibration")


def transform(xyz, xyzw):
    xyz, quat = np.asarray(xyz, float), np.asarray(xyzw, float)
    if xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(np.r_[xyz, quat]).all() or np.linalg.norm(quat) < 1e-9:
        raise ValueError("invalid rigid transform")
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rotation.from_quat(quat).as_matrix(), xyz
    return T


def transform_dict(T):
    return dict(xyz=T[:3, 3].tolist(), xyzw=Rotation.from_matrix(T[:3, :3]).as_quat().tolist())


def mean_pose(poses):
    T = np.eye(4)
    T[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
    T[:3, :3] = Rotation.from_matrix(np.array([p[:3, :3] for p in poses])).mean().as_matrix()
    return T


def pose_error(predicted, measured):
    return np.r_[predicted[:3, 3] - measured[:3, 3],
                 Rotation.from_matrix(measured[:3, :3].T @ predicted[:3, :3]).as_rotvec()]


def smooth_segment(start, end, speed, acceleration, rate):
    """Quintic interpolation; peak speed and acceleration bounded, both endpoints included."""
    start, end = np.asarray(start, float), np.asarray(end, float)
    if min(speed, acceleration, rate) <= 0:
        raise ValueError("motion limits must be positive")
    distance = np.max(np.abs(end - start))
    duration = max(1.875 * distance / speed, np.sqrt(5.774 * distance / acceleration), 1 / rate)
    count = max(1, int(np.ceil(duration * rate)))
    u = np.linspace(0, 1, count + 1)
    return start + (10*u**3 - 15*u**4 + 6*u**5)[:, None] * (end-start), duration/count


@dataclass
class Observation:
    q: np.ndarray
    marker_in_base: np.ndarray
    pose_index: int


class HandModel:
    def __init__(self, urdf, base_frame="fc", tip_frame="back_arm_end_effector"):
        self.urdf = urdf
        self.model = pin.buildModelFromXML(urdf)
        self.data = self.model.createData()
        if not all(self.model.existFrame(n) for n in (base_frame, tip_frame)):
            raise ValueError("base/tip frame missing from URDF")
        self.base, self.tip = [self.model.getFrameId(n) for n in (base_frame, tip_frame)]
        self.length_joints = ["back_arm_joint2", "back_arm_joint3"]
        self.length_ids = [self.model.getJointId(n) for n in self.length_joints]
        if any(j == 0 for j in self.length_ids):
            raise ValueError("back-arm joint missing")
        self.nominal = [self.model.jointPlacements[j].translation.copy() for j in self.length_ids]
        self.indices = {n: self.model.joints[i].idx_q for i, n in enumerate(self.model.names)
                        if i and self.model.joints[i].nq == 1}

    def configuration(self, values):
        q = pin.neutral(self.model)
        for name, value in values.items():
            if name in self.indices:
                q[self.indices[name]] = value
        return q

    def fk(self, q, corrections):
        for joint, nominal, delta in zip(self.length_ids, self.nominal, corrections):
            self.model.jointPlacements[joint].translation = nominal + np.array([delta, 0., 0.])
        pin.framesForwardKinematics(self.model, self.data, q)
        return (self.data.oMf[self.base].inverse() * self.data.oMf[self.tip]).homogeneous.copy()

    def corrected_urdf(self, corrections):
        root = ET.fromstring(self.urdf)
        for name, delta in zip(self.length_joints, corrections):
            origin = root.find("./joint[@name='%s']/origin" % name)
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            xyz[0] += delta
            origin.set("xyz", " ".join("%.12g" % v for v in xyz))
        return ET.tostring(root, encoding="unicode")


def metrics(model, samples, lengths, mount):
    errors = np.array([pose_error(model.fk(s.q, lengths) @ mount, s.marker_in_base) for s in samples])
    return dict(samples=len(errors), rmse_components=np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                bias_components=errors.mean(axis=0).tolist(),
                position_rmse_m=float(np.sqrt(np.mean(np.sum(errors[:, :3]**2, axis=1)))),
                orientation_rmse_rad=float(np.sqrt(np.mean(np.sum(errors[:, 3:]**2, axis=1)))))


def fit(model, observations, length_bound=.02, position_sigma=.001, angle_sigma=.01):
    """Every fourth pose held out; no encoder offsets, no base extrinsic estimation."""
    if min(length_bound, position_sigma, angle_sigma) <= 0:
        raise ValueError("fit scales must be positive")
    poses = sorted({s.pose_index for s in observations})
    if len(poses) < 8:
        raise ValueError("at least eight calibration poses are required")
    held_out = set(poses[3::4])
    train = [s for s in observations if s.pose_index not in held_out]
    validation = [s for s in observations if s.pose_index in held_out]
    Y0 = mean_pose([np.linalg.inv(model.fk(s.q, [0, 0])) @ s.marker_in_base for s in train])

    def mount(z):
        T = np.eye(4)
        T[:3, 3], T[:3, :3] = z[:3], Y0[:3, :3] @ Rotation.from_rotvec(z[3:]).as_matrix()
        return T

    scales = np.array([position_sigma]*3 + [angle_sigma]*3)

    def residual(x):
        Y = mount(x[2:])
        return np.concatenate([pose_error(model.fk(s.q, x[:2]) @ Y, s.marker_in_base)/scales for s in train])

    solution = least_squares(residual, np.r_[0., 0., Y0[:3, 3], 0., 0., 0.],
                             bounds=(np.r_[[-length_bound]*2, [-np.inf]*6],
                                     np.r_[[length_bound]*2, [np.inf]*6]),
                             loss="soft_l1", x_scale="jac", max_nfev=200)
    if not solution.success or not np.isfinite(solution.x).all():
        raise ValueError("calibration did not converge: " + solution.message)
    norms = np.linalg.norm(solution.jac, axis=0)
    if np.min(norms) < 1e-8:
        raise ValueError("unobservable parameters")
    singular = np.linalg.svd(solution.jac/norms, compute_uv=False)
    if singular[-1]/singular[0] < 1e-3:
        raise ValueError("insufficient joint excitation; not identifiable")
    if np.max(np.abs(solution.x[:2])) >= .98*length_bound:
        raise ValueError("length correction reached bound; inspect data/model")
    Y = mount(solution.x[2:])
    rigid = least_squares(lambda z: np.concatenate([
        pose_error(model.fk(s.q, [0, 0]) @ mount(z), s.marker_in_base)/scales for s in train]),
        solution.x[2:], loss="soft_l1")
    nominal_mount = mount(rigid.x)
    return dict(length_corrections_m=solution.x[:2].tolist(), tip_to_marker=transform_dict(Y),
                marker_to_tip=transform_dict(np.linalg.inv(Y)),
                train=metrics(model, train, solution.x[:2], Y),
                validation=metrics(model, validation, solution.x[:2], Y),
                nominal_train=metrics(model, train, [0, 0], nominal_mount),
                nominal_validation=metrics(model, validation, [0, 0], nominal_mount),
                normalized_jacobian_singular_values=singular.tolist(),
                validation_pose_indices=sorted(held_out),
                nominal_per_pose=[dict(pose_index=p, **metrics(model, [s for s in observations if s.pose_index == p],
                                                             [0, 0], nominal_mount)) for p in poses],
                per_pose=[dict(pose_index=p, **metrics(model, [s for s in observations if s.pose_index == p],
                                                     solution.x[:2], Y)) for p in poses])


def fit_positions(model, observations, length_bound=.02, position_sigma=.001):
    """Fit five observable parameters from points; never invent marker orientation."""
    if min(length_bound, position_sigma) <= 0:
        raise ValueError("fit scales must be positive")
    poses = sorted({s.pose_index for s in observations})
    if len(poses) < 8:
        raise ValueError("at least eight calibration poses are required")
    held_out = set(poses[3::4])
    train = [s for s in observations if s.pose_index not in held_out]
    validation = [s for s in observations if s.pose_index in held_out]

    def errors(samples, lengths, offset):
        result = []
        for s in samples:
            F = model.fk(s.q, lengths)
            result.append(F[:3, 3] + F[:3, :3] @ offset - s.marker_in_base[:3, 3])
        return np.asarray(result)

    def stats(samples, lengths, offset):
        e = errors(samples, lengths, offset)
        return dict(samples=len(e), rmse_components=np.sqrt(np.mean(e**2, axis=0)).tolist(),
                    bias_components=e.mean(axis=0).tolist(),
                    position_rmse_m=float(np.sqrt(np.mean(np.sum(e**2, axis=1)))))

    initial = np.mean([(np.linalg.inv(model.fk(s.q, [0, 0])) @
                       np.r_[s.marker_in_base[:3, 3], 1])[:3] for s in train], axis=0)
    solution = least_squares(lambda x: (errors(train, x[:2], x[2:])/position_sigma).ravel(),
                             np.r_[0., 0., initial],
                             bounds=([-length_bound]*2 + [-np.inf]*3,
                                     [length_bound]*2 + [np.inf]*3),
                             loss="soft_l1", x_scale="jac", max_nfev=200)
    if not solution.success or not np.isfinite(solution.x).all():
        raise ValueError("position calibration did not converge")
    norms = np.linalg.norm(solution.jac, axis=0)
    if min(norms) < 1e-8:
        raise ValueError("unobservable parameters")
    singular = np.linalg.svd(solution.jac/norms, compute_uv=False)
    if singular[-1]/singular[0] < 1e-3:
        raise ValueError("insufficient joint excitation; not identifiable")
    if max(abs(solution.x[:2])) >= .98*length_bound:
        raise ValueError("length correction reached bound; inspect data/model")
    lengths, offset = solution.x[:2], solution.x[2:]
    nominal = least_squares(lambda v: (errors(train, [0, 0], v)/position_sigma).ravel(),
                            initial, loss="soft_l1")
    return dict(length_corrections_m=lengths.tolist(), tip_to_marker_xyz_m=offset.tolist(),
                nominal_tip_to_marker_xyz_m=nominal.x.tolist(),
                orientation_source="base_mocap_and_encoder_fk; marker_orientation_unobserved",
                train=stats(train, lengths, offset), validation=stats(validation, lengths, offset),
                nominal_train=stats(train, [0, 0], nominal.x),
                nominal_validation=stats(validation, [0, 0], nominal.x),
                validation_pose_indices=sorted(held_out),
                normalized_jacobian_singular_values=singular.tolist(),
                per_pose=[dict(pose_index=p, **stats([s for s in observations if s.pose_index == p],
                                                   lengths, offset)) for p in poses])


class WorkingArmCollision:
    """Robot self-collision pairs involving the back arm, excluding adjacent links."""
    def __init__(self, hand_model, hand_radius=.03):
        import coal
        from aerial_motion_planning.ik import prepare_collision_geometry
        self.model = hand_model.model.copy()
        self.data = self.model.createData()
        self.geometry = pin.buildGeomFromUrdfString(self.model, hand_model.urdf, pin.GeometryType.COLLISION)
        prepare_collision_geometry(self.model, self.geometry,
                                   {f.name for f in self.model.frames if f.name.startswith("thrust")},
                                   convex_meshes=True)
        if not np.isfinite(hand_radius) or hand_radius <= 0:
            raise ValueError("hand collision radius must be positive")
        # The URDF tip is a virtual frame with no collision geometry. Include the
        # physical hand/marker envelope instead of checking link meshes alone.
        tip = self.model.frames[hand_model.tip]
        self.geometry.addGeometryObject(pin.GeometryObject(
            "calibration_hand_envelope", tip.parentJoint, hand_model.tip,
            tip.placement, coal.Sphere(hand_radius)))
        adjacent = set()
        for j in ET.fromstring(hand_model.urdf).findall("joint"):
            a, b = j.find("parent").get("link"), j.find("child").get("link")
            adjacent.update(((a, b), (b, a)))
        shoulder = self.model.getJointId("back_arm_joint1")

        def moving(j):
            while j:
                if j == shoulder:
                    return True
                j = self.model.parents[j]
            return False

        objects = self.geometry.geometryObjects
        self.pairs = []
        for i, a in enumerate(objects):
            for j in range(i+1, len(objects)):
                b = objects[j]
                pair = (self.model.frames[a.parentFrame].name, self.model.frames[b.parentFrame].name)
                if a.parentJoint != b.parentJoint and pair not in adjacent and (moving(a.parentJoint) or moving(b.parentJoint)):
                    self.geometry.addCollisionPair(pin.CollisionPair(i, j))
                    self.pairs.append(pair)
        self.gdata = pin.GeometryData(self.geometry)

    def check(self, q, margin=0.):
        if margin > 0:
            pin.computeDistances(self.model, self.data, self.geometry, self.gdata, q)
            return [pair for pair, result in zip(self.pairs, self.gdata.distanceResults)
                    if result.min_distance <= margin]
        pin.computeCollisions(self.model, self.data, self.geometry, self.gdata, q, False)
        return [pair for pair, result in zip(self.pairs, self.gdata.collisionResults) if result.isCollision()]
