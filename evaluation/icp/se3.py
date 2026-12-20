"""Pure SE(3) algebra for the offline ICP benchmark: inverse, log/exp, polar projection, deskew.

Split out of evaluation/icp_benchmark.py (2026-12-20). Nothing here reads a run, a config or truth: these
are matrix functions on float64 arrays, which is why they are the part of the benchmark that is unit-tested
exhaustively without any external ICP library installed.
"""
from __future__ import annotations

import math

import numpy as np

from portal_core.calibration.pinhole import rotmat_to_rpy_deg


def project_se3(T: np.ndarray) -> np.ndarray:
    """Project a 4x4 homogeneous transform onto SE(3) via SVD polar decomposition of R.

    Prevents floating-point non-orthogonality (~1e-16) from amplifying by (1+sqrt(2))^k
    across repeated invert_se3(last_pose) @ new_pose / last_pose @ last_delta updates.
    """
    M = np.asarray(T, dtype=np.float64)
    if M.shape != (4, 4):
        raise ValueError(f'project_se3: expected (4, 4), got {M.shape}')
    U, _, Vt = np.linalg.svd(M[:3, :3])
    R = U @ Vt
    if np.linalg.det(R) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R
    out[:3, 3] = M[:3, 3]
    return out


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Exact rigid-body inverse of a 4x4 SE(3) transform."""
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f'invert_se3: expected (4, 4), got {T.shape}')
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def _skew(w: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]], dtype=np.float64)


def se3_log(T: np.ndarray) -> np.ndarray:
    """Logarithm map SE(3) -> R^6 twist [v_x, v_y, v_z, w_x, w_y, w_z] (Rodrigues exact)."""
    T = np.asarray(T, dtype=np.float64)
    R, t = T[:3, :3], T[:3, 3]
    cos_th = float(np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0))
    theta = math.acos(cos_th)
    if theta < 1e-9:
        w = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
        return np.concatenate([t, w])
    factor = theta / (2.0 * math.sin(theta))
    w = factor * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    W = _skew(w)
    th2 = theta * theta
    half = 0.5 * theta
    c = (1.0 - half / math.tan(half)) / th2
    V_inv = np.eye(3, dtype=np.float64) - 0.5 * W + c * (W @ W)
    v = V_inv @ t
    return np.concatenate([v, w])


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Exponential map R^6 twist [v, w] -> 4x4 SE(3) matrix."""
    xi = np.asarray(xi, dtype=np.float64)
    v, w = xi[:3], xi[3:]
    theta = float(np.linalg.norm(w))
    W = _skew(w)
    W2 = W @ W
    if theta < 1e-9:
        R = np.eye(3, dtype=np.float64) + W + 0.5 * W2
        V = np.eye(3, dtype=np.float64) + 0.5 * W + (1.0 / 6.0) * W2
    else:
        th2 = theta * theta
        sin_th, cos_th = math.sin(theta), math.cos(theta)
        R = np.eye(3, dtype=np.float64) + (sin_th / theta) * W + ((1.0 - cos_th) / th2) * W2
        V = (np.eye(3, dtype=np.float64)
             + ((1.0 - cos_th) / th2) * W
             + ((theta - sin_th) / (th2 * theta)) * W2)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = V @ v
    return T


def deskew_points_se3(xyz: np.ndarray, times: np.ndarray, t_ref: float,
                      delta_T_icp: np.ndarray, dt_period: float) -> np.ndarray:
    """Compensate intra-scan motion of portal-frame points to reference instant t_ref.

    delta_T_icp is the previous virtual-sensor relative step T_{k-2}^{-1} @ T_{k-1} over dt_period
    (for a cart moving +s along +X, delta_T_icp has translation ~[-s, 0, 0]).
    A point observed at t_i = t_ref + dt is shifted by exp((dt / dt_period) * log(delta_T_icp))
    so all returns in the scan align to where the cart was at t_ref.
    """
    pts = np.asarray(xyz, dtype=np.float64)
    if len(pts) == 0 or not np.isfinite(dt_period) or dt_period <= 0.0:
        return pts.copy()
    xi = se3_log(delta_T_icp)
    if float(np.linalg.norm(xi)) < 1e-12:
        return pts.copy()
    alpha = (np.asarray(times, dtype=np.float64) - float(t_ref)) / float(dt_period)
    v, w = xi[:3], xi[3:]
    w_norm = float(np.linalg.norm(w))
    if w_norm < 1e-9:
        # Pure translation fast path (exact and vectorised)
        return pts + alpha[:, None] * v[None, :]
    # Exact vectorised Rodrigues SE(3) exp for each point's alpha_i
    th = alpha * w_norm
    u = w / w_norm
    u_dot_p = pts @ u
    u_cross_p = np.cross(u[None, :], pts)
    cos_th = np.cos(th)[:, None]
    sin_th = np.sin(th)[:, None]
    rot_p = pts * cos_th + u_cross_p * sin_th + u[None, :] * (u_dot_p[:, None] * (1.0 - cos_th))
    # Translation V(alpha * w) @ (alpha * v)
    u_dot_v = float(np.dot(u, v))
    u_cross_v = np.cross(u, v)
    th_safe = np.where(np.abs(th) > 1e-9, th, 1.0)
    a_sin = np.where(np.abs(th) > 1e-9, np.sin(th) / th_safe, 1.0)
    a_cos = np.where(np.abs(th) > 1e-9, (1.0 - np.cos(th)) / th_safe, 0.5 * th)
    a_par = np.where(np.abs(th) > 1e-9, (th - np.sin(th)) / th_safe, (th * th) / 6.0)
    trans = (alpha[:, None] * (
        v[None, :] * a_sin[:, None]
        + u_cross_v[None, :] * a_cos[:, None]
        + u[None, :] * (u_dot_v * a_par[:, None])
    ))
    return rot_p + trans


def pose_to_cart_state(T_icp: np.ndarray) -> dict:
    """Convert moving-sensor pose T_icp = T_{cart0 <- portal(t)} into cart state in the portal frame."""
    T_cart = invert_se3(T_icp)
    roll, pitch, yaw = rotmat_to_rpy_deg(T_cart[:3, :3])
    return dict(
        x=float(T_cart[0, 3]),
        y=float(T_cart[1, 3]),
        z=float(T_cart[2, 3]),
        roll_deg=float(roll),
        pitch_deg=float(pitch),
        yaw_deg=float(yaw),
    )
