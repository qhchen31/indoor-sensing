"""SE(3) evaluator primitives. Convention: T_A_B maps B coordinates into A."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def pose(xyz, quaternion_xyzw):
    p, q = np.asarray(xyz, float), np.asarray(quaternion_xyzw, float)
    if p.shape != (3,) or q.shape != (4,) or not np.isfinite(np.r_[p, q]).all():
        raise ValueError("nonfinite or malformed pose")
    if abs(np.linalg.norm(q) - 1) > 1e-6:
        raise ValueError("quaternion must be normalized xyzw")
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = Rotation.from_quat(q).as_matrix(), p
    return t


def check_transform(t):
    t = np.asarray(t, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6, rtol=0)
            or abs(np.linalg.det(t[:3, :3]) - 1) > 1e-6):
        raise ValueError("not an SE3 transform")
    return t


def transform(t, points):
    t = check_transform(t)
    points = np.asarray(points, float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("expected Nx3 points")
    return points @ t[:3, :3].T + t[:3, 3]


def angle_deg(rotation):
    return float(np.rad2deg(Rotation.from_matrix(rotation).magnitude()))


def interpolate_poses(stamps, poses, query_stamps):
    """Truth interpolation only; reject extrapolation, duplicate stamps and resets."""
    stamps = np.asarray(stamps, dtype=np.int64)
    query = np.atleast_1d(np.asarray(query_stamps, dtype=np.int64))
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError("strictly increasing truth timestamps required")
    if len(poses) != len(stamps) or (len(query) and (min(query) < stamps[0] or max(query) > stamps[-1])):
        raise ValueError("truth extrapolation or length mismatch")
    poses = np.array([check_transform(t) for t in poses])
    times = (stamps - stamps[0]).astype(float) / 1e9
    qt = (query - stamps[0]).astype(float) / 1e9
    out = np.broadcast_to(np.eye(4), (len(query), 4, 4)).copy()
    out[:, :3, :3] = Slerp(times, Rotation.from_matrix(poses[:, :3, :3]))(qt).as_matrix()
    for axis in range(3):
        out[:, axis, 3] = np.interp(qt, times, poses[:, axis, 3])
    return out


class PoseInterpolator:
    """Validated, cached truth interpolation for streaming per-point evaluation."""
    def __init__(self, stamps, poses):
        self.stamps = np.asarray(stamps, np.int64)
        if len(stamps) < 2 or np.any(np.diff(self.stamps) <= 0) or len(poses) != len(stamps):
            raise ValueError("invalid truth trajectory")
        self.poses = np.array([check_transform(t) for t in poses])
        self.times = (self.stamps-self.stamps[0]).astype(float)/1e9
        self.rotations = Slerp(self.times, Rotation.from_matrix(self.poses[:, :3, :3]))

    def __call__(self, query):
        query = np.atleast_1d(np.asarray(query, np.int64))
        if not len(query) or min(query) < self.stamps[0] or max(query) > self.stamps[-1]:
            raise ValueError("empty query or truth extrapolation")
        qt = (query-self.stamps[0]).astype(float)/1e9
        out = np.broadcast_to(np.eye(4), (len(query), 4, 4)).copy()
        out[:, :3, :3] = self.rotations(qt).as_matrix()
        for axis in range(3):
            out[:, axis, 3] = np.interp(qt, self.times, self.poses[:, axis, 3])
        return out


def project(points_camera, intrinsics):
    """Optical z is depth; invalid and behind-camera points produce NaN pixels."""
    points = np.asarray(points_camera, float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("expected Nx3")
    fx, fy, cx, cy = np.asarray(intrinsics, float)
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        raise ValueError("invalid intrinsics")
    valid = np.isfinite(points).all(axis=1) & (points[:, 2] > 0)
    uv = np.full((len(points), 2), np.nan)
    uv[valid] = points[valid, :2] / points[valid, 2, None] * [fx, fy] + [cx, cy]
    return uv, valid


def lidar_to_camera(t_o_b_scan, t_o_b_camera, t_b_l, t_b_c):
    for t in (t_o_b_scan, t_o_b_camera, t_b_l, t_b_c):
        check_transform(t)
    return np.linalg.inv(t_b_c) @ np.linalg.inv(t_o_b_camera) @ t_o_b_scan @ t_b_l


def ego_deskew(raw_xyz, point_t_o_l, end_t_o_l):
    """Same raw returns, including dynamic returns; compensate ego motion only."""
    points = np.asarray(raw_xyz, float)
    transforms = np.asarray([check_transform(t) for t in point_t_o_l])
    if len(points) != len(transforms):
        raise ValueError("point timestamps/transforms mismatch")
    world = np.einsum("nij,nj->ni", transforms[:, :3, :3], points) + transforms[:, :3, 3]
    return transform(np.linalg.inv(check_transform(end_t_o_l)), world)
