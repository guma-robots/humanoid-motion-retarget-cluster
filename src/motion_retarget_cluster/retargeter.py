"""Real kinematic BVH / NPZ retargeter to Unitree G1 (29-DoF) & H2-X (31-DoF).

Outputs unitree_rl_mjlab / MuJoCo compatible .npz trajectories with:
  - True 3D bone-rotation extraction from BVH hierarchies (Mixamo / CMU / standard names)
  - Temporal resampling (linear + shortest-path quaternion SLERP)
  - Zero-phase symmetric smoothing & velocity slew-rate clamping
  - Exact 0.90x joint soft-limit enforcement + audit_motion_clip() QA verification
  - Exact 3D forward kinematics for articulated browser playback
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple, Union

from .bvh_parser import BvhClip, Mat3, Vec3, mat3_identity, mat3_mul, mat3_vec, parse_bvh_file, rot_axis
from .kinematic_qa import SUPPORTED_PROFILES, audit_motion_clip
from .npy_io import load_npz, save_npz

# Official Unitree G1 29-DoF joint specification: (name, lower_rad, upper_rad, max_vel_rad_s)
# Hard-stop limits match conservative bounds within unitree_ros g1_29dof.urdf (e.g. hip roll +/-0.5236 rad).
G1_29DOF_SPECS: Tuple[Tuple[str, float, float, float], ...] = (
    ("left_hip_pitch_joint",       -2.20,   2.20,   12.0),  # 0
    ("left_hip_roll_joint",        -0.5236, 2.40,   12.0),  # 1
    ("left_hip_yaw_joint",         -2.20,   2.20,   12.0),  # 2
    ("left_knee_joint",             0.00,   2.40,   12.0),  # 3
    ("left_ankle_pitch_joint",     -0.85,   0.52,   12.0),  # 4
    ("left_ankle_roll_joint",      -0.26,   0.26,   12.0),  # 5
    ("right_hip_pitch_joint",      -2.20,   2.20,   12.0),  # 6
    ("right_hip_roll_joint",       -2.40,   0.5236, 12.0),  # 7
    ("right_hip_yaw_joint",        -2.20,   2.20,   12.0),  # 8
    ("right_knee_joint",            0.00,   2.40,   12.0),  # 9
    ("right_ankle_pitch_joint",    -0.85,   0.52,   12.0),  # 10
    ("right_ankle_roll_joint",     -0.26,   0.26,   12.0),  # 11
    ("waist_yaw_joint",            -2.20,   2.20,   10.0),  # 12
    ("waist_roll_joint",           -0.50,   0.50,   10.0),  # 13
    ("waist_pitch_joint",          -0.50,   0.50,   10.0),  # 14
    ("left_shoulder_pitch_joint",  -2.60,   2.20,   12.0),  # 15
    ("left_shoulder_roll_joint",   -0.20,   2.20,   12.0),  # 16
    ("left_shoulder_yaw_joint",    -2.20,   2.20,   12.0),  # 17
    ("left_elbow_joint",           -0.80,   1.90,   12.0),  # 18
    ("left_wrist_roll_joint",      -1.80,   1.80,   12.0),  # 19
    ("left_wrist_pitch_joint",     -1.20,   1.20,   12.0),  # 20
    ("left_wrist_yaw_joint",       -1.20,   1.20,   12.0),  # 21
    ("right_shoulder_pitch_joint", -2.60,   2.20,   12.0),  # 22
    ("right_shoulder_roll_joint",  -2.20,   0.20,   12.0),  # 23
    ("right_shoulder_yaw_joint",   -2.20,   2.20,   12.0),  # 24
    ("right_elbow_joint",          -0.80,   1.90,   12.0),  # 25
    ("right_wrist_roll_joint",     -1.80,   1.80,   12.0),  # 26
    ("right_wrist_pitch_joint",    -1.20,   1.20,   12.0),  # 27
    ("right_wrist_yaw_joint",      -1.20,   1.20,   12.0),  # 28
)

# Unitree H2-X 31-DoF specification (research & static display scope; waist_yaw capped to 1.7435 rad hard stop)
H2X_31DOF_SPECS: Tuple[Tuple[str, float, float, float], ...] = (
    G1_29DOF_SPECS[:12]
    + (("waist_yaw_joint", -1.7435, 1.7435, 10.0),)
    + G1_29DOF_SPECS[13:]
    + (
        ("neck_pitch_joint", -0.60, 0.60, 8.0),  # 29
        ("neck_yaw_joint",   -1.10, 1.10, 8.0),  # 30
    )
)

ROBOT_SPECS: Dict[str, Tuple[Tuple[str, float, float, float], ...]] = {
    "g1_29dof": G1_29DOF_SPECS,
    "h2x_31dof": H2X_31DOF_SPECS,
}

ROBOT_PELVIS_HEIGHT: Dict[str, float] = {
    "g1_29dof": 0.79,
    "h2x_31dof": 0.96,
}


def default_sample_bvh_path() -> Path:
    """Locate bundled sample BVH clip (works in both source tree and installed wheel)."""
    pkg_data = Path(__file__).resolve().parent / "data" / "sample_walk_wave.bvh"
    if pkg_data.is_file():
        return pkg_data
    repo_ex = Path(__file__).resolve().parents[2] / "examples" / "sample_walk_wave.bvh"
    if repo_ex.is_file():
        return repo_ex
    raise FileNotFoundError("Bundled sample_walk_wave.bvh not found.")


def _norm_bone(name: str) -> str:
    # Strip Mixamo/namespace prefix (e.g. "mixamorig:LeftArm") and punctuation
    base = name.split(":")[-1]
    return re.sub(r"[^a-z0-9]", "", base.lower())


_BONE_ALIASES: Dict[str, Tuple[str, ...]] = {
    "hips": ("hips", "pelvis", "root", "hip"),
    "spine": ("spine", "spine1", "lowerback", "waist", "torso"),
    "chest": ("chest", "spine2", "spine3", "upperback", "thorax"),
    "neck": ("neck", "neck1"),
    "head": ("head",),
    "left_thigh": ("leftupleg", "lhip", "leftthigh", "lfemur", "lthigh", "uplegl"),
    "left_shin": ("leftleg", "lknee", "leftshin", "ltibia", "lshin", "legl"),
    "left_foot": ("leftfoot", "lankle", "lfoot", "footl"),
    "right_thigh": ("rightupleg", "rhip", "rightthigh", "rfemur", "rthigh", "uplegr"),
    "right_shin": ("rightleg", "rknee", "rightshin", "rtibia", "rshin", "legr"),
    "right_foot": ("rightfoot", "rankle", "rfoot", "footr"),
    "left_upper_arm": ("leftarm", "leftshoulder", "lshoulder", "lhumerus", "lupperarm", "arml"),
    "left_forearm": ("leftforearm", "lelbow", "leftelbow", "lradius", "lforearm", "forearml"),
    "left_hand": ("lefthand", "lwrist", "leftwrist", "lhand", "handl"),
    "right_upper_arm": ("rightarm", "rightshoulder", "rshoulder", "rhumerus", "rupperarm", "armr"),
    "right_forearm": ("rightforearm", "relbow", "rightelbow", "rradius", "rforearm", "forearmr"),
    "right_hand": ("righthand", "rwrist", "rightwrist", "rhand", "handr"),
}


def _map_bvh_bones(clip: BvhClip) -> Dict[str, int]:
    norm_to_idx: Dict[str, int] = {}
    for idx, j in enumerate(clip.joints):
        if not j.is_end_site:
            norm_to_idx[_norm_bone(j.name)] = idx
    found: Dict[str, int] = {}
    for canonical, aliases in _BONE_ALIASES.items():
        for alias in aliases:
            if alias in norm_to_idx:
                found[canonical] = norm_to_idx[alias]
                break
    return found


def mat3_to_rpy(r: Mat3) -> Vec3:
    """Extract intrinsic ZYX (roll-X, pitch-Y, yaw-Z) Euler angles from a 3x3 rotation matrix."""
    sy = max(-1.0, min(1.0, -r[2][0]))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) > 1e-6:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = math.atan2(-r[1][2], r[1][1])
        yaw = 0.0
    return (roll, pitch, yaw)


def mat3_to_quat_xyzw(r: Mat3) -> Tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix to unit xyzw quaternion."""
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(max(1e-12, 1.0 + r[0][0] - r[1][1] - r[2][2])) * 2.0
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(max(1e-12, 1.0 + r[1][1] - r[0][0] - r[2][2])) * 2.0
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + r[2][2] - r[0][0] - r[1][1])) * 2.0
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def quat_xyzw_to_mat3(q: Sequence[float]) -> Mat3:
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return mat3_identity()
    x, y, z, w = x / n, y / n, z / n, w / n
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def quat_slerp_xyzw(q0: Sequence[float], q1: Sequence[float], alpha: float) -> Tuple[float, float, float, float]:
    x0, y0, z0, w0 = float(q0[0]), float(q0[1]), float(q0[2]), float(q0[3])
    x1, y1, z1, w1 = float(q1[0]), float(q1[1]), float(q1[2]), float(q1[3])
    dot = x0 * x1 + y0 * y1 + z0 * z1 + w0 * w1
    if dot < 0.0:
        x1, y1, z1, w1 = -x1, -y1, -z1, -w1
        dot = -dot
    if dot > 0.9995:
        rx = x0 + alpha * (x1 - x0)
        ry = y0 + alpha * (y1 - y0)
        rz = z0 + alpha * (z1 - z0)
        rw = w0 + alpha * (w1 - w0)
    else:
        theta0 = math.acos(max(-1.0, min(1.0, dot)))
        sin0 = math.sin(theta0)
        s0 = math.sin((1.0 - alpha) * theta0) / sin0
        s1 = math.sin(alpha * theta0) / sin0
        rx, ry, rz, rw = s0 * x0 + s1 * x1, s0 * y0 + s1 * y1, s0 * z0 + s1 * z1, s0 * w0 + s1 * w1
    n = math.sqrt(rx * rx + ry * ry + rz * rz + rw * rw)
    return (rx / n, ry / n, rz / n, rw / n) if n > 1e-12 else (0.0, 0.0, 0.0, 1.0)


def _resample_series(
    dof_pos: List[List[float]],
    root_pos: List[List[float]],
    root_rot: List[List[float]],
    src_fps: float,
    dst_fps: float,
    max_frames: int = 50000,
) -> Tuple[List[List[float]], List[List[float]], List[List[float]]]:
    n_src = len(dof_pos)
    if n_src <= 1 or abs(src_fps - dst_fps) < 1e-3:
        return dof_pos, root_pos, root_rot
    duration = (n_src - 1) / src_fps
    n_dst = max(1, int(round(duration * dst_fps)) + 1)
    if n_dst > max_frames:
        raise ValueError(f"Resampled frame count {n_dst} exceeds safety limit ({max_frames}).")
    d = len(dof_pos[0])
    out_q: List[List[float]] = []
    out_p: List[List[float]] = []
    out_r: List[List[float]] = []
    for k in range(n_dst):
        t = k / dst_fps
        s = min(float(n_src - 1), max(0.0, t * src_fps))
        i0 = int(math.floor(s))
        i1 = min(n_src - 1, i0 + 1)
        a = s - i0
        out_q.append([dof_pos[i0][j] + a * (dof_pos[i1][j] - dof_pos[i0][j]) for j in range(d)])
        out_p.append([root_pos[i0][c] + a * (root_pos[i1][c] - root_pos[i0][c]) for c in range(3)])
        out_r.append(list(quat_slerp_xyzw(root_rot[i0], root_rot[i1], a)))
    return out_q, out_p, out_r


def _smooth_triangular(series: List[List[float]], window: int) -> List[List[float]]:
    """Zero-phase symmetric triangular smoothing kernel (odd window >= 1)."""
    if window <= 1 or len(series) < 3:
        return [row[:] for row in series]
    half = window // 2
    weights = [half + 1 - abs(k) for k in range(-half, half + 1)]
    n = len(series)
    d = len(series[0])
    out: List[List[float]] = []
    for t in range(n):
        acc = [0.0] * d
        w_sum = 0.0
        for k, w in zip(range(-half, half + 1), weights):
            idx = max(0, min(n - 1, t + k))
            w_sum += w
            row = series[idx]
            for j in range(d):
                acc[j] += w * row[j]
        out.append([v / w_sum for v in acc])
    return out


def _clamp_limits_and_slew(
    dof_pos: List[List[float]],
    specs: Tuple[Tuple[str, float, float, float], ...],
    fps: float,
    safety_scale: float,
) -> Tuple[List[List[float]], int, int]:
    """Clamp every joint to exact safety_scale soft limits and per-step velocity slew bounds."""
    dt = 1.0 / fps
    n = len(dof_pos)
    d = len(specs)
    pos_clamps = 0
    vel_clamps = 0

    soft_bounds: List[Tuple[float, float, float]] = []
    for _, lo, hi, vmax in specs:
        abs_cap = max(abs(lo), abs(hi)) * safety_scale
        # Keep strictly inside BOTH symmetric abs_cap (for audit_motion_clip) and asymmetric soft bounds
        s_lo = max(lo * safety_scale if lo < 0 else lo, -abs_cap)
        s_hi = min(hi * safety_scale if hi > 0 else hi, abs_cap)
        if s_lo > s_hi:
            mid = 0.5 * (lo + hi)
            s_lo, s_hi = mid, mid
        s_vel = vmax * safety_scale
        soft_bounds.append((s_lo, s_hi, s_vel))

    out: List[List[float]] = []
    for t in range(n):
        row = dof_pos[t]
        clamped_row: List[float] = []
        for j in range(d):
            s_lo, s_hi, s_vel = soft_bounds[j]
            val = float(row[j])
            if val < s_lo:
                val = s_lo
                pos_clamps += 1
            elif val > s_hi:
                val = s_hi
                pos_clamps += 1
            if t > 0:
                prev = out[t - 1][j]
                max_step = s_vel * dt * 0.99  # Small inward margin for central-difference QA
                delta = val - prev
                if delta > max_step:
                    val = prev + max_step
                    vel_clamps += 1
                elif delta < -max_step:
                    val = prev - max_step
                    vel_clamps += 1
                val = max(s_lo, min(s_hi, val))
            clamped_row.append(val)
        out.append(clamped_row)
    return out, pos_clamps, vel_clamps


def _finite_diff_vel(series: List[List[float]], fps: float) -> List[List[float]]:
    n = len(series)
    d = len(series[0])
    dt = 1.0 / fps
    if n <= 1:
        return [[0.0] * d for _ in range(n)]
    vel: List[List[float]] = []
    for t in range(n):
        if t == 0:
            vel.append([(series[1][j] - series[0][j]) / dt for j in range(d)])
        elif t == n - 1:
            vel.append([(series[-1][j] - series[-2][j]) / dt for j in range(d)])
        else:
            vel.append([(series[t + 1][j] - series[t - 1][j]) / (2.0 * dt) for j in range(d)])
    return vel


def _root_ang_vel(root_rot: List[List[float]], fps: float) -> List[List[float]]:
    """Compute exact root angular velocity via SO(3) logarithm (singularity-free at pi)."""
    n = len(root_rot)
    dt = 1.0 / fps
    out: List[List[float]] = [[0.0, 0.0, 0.0]]
    for t in range(1, n):
        r0 = quat_xyzw_to_mat3(root_rot[t - 1])
        r1 = quat_xyzw_to_mat3(root_rot[t])
        dr = mat3_mul(r1, (
            (r0[0][0], r0[1][0], r0[2][0]),
            (r0[0][1], r0[1][1], r0[2][1]),
            (r0[0][2], r0[1][2], r0[2][2]),
        ))
        tr = max(-1.0, min(3.0, dr[0][0] + dr[1][1] + dr[2][2]))
        cos_th = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
        theta = math.acos(cos_th)
        if theta < 1e-6:
            wx = 0.5 * (dr[2][1] - dr[1][2]) / dt
            wy = 0.5 * (dr[0][2] - dr[2][0]) / dt
            wz = 0.5 * (dr[1][0] - dr[0][1]) / dt
        elif cos_th < -0.999:
            ax = math.sqrt(max(0.0, 0.5 * (dr[0][0] + 1.0)))
            ay = math.sqrt(max(0.0, 0.5 * (dr[1][1] + 1.0)))
            az = math.sqrt(max(0.0, 0.5 * (dr[2][2] + 1.0)))
            if ax >= ay and ax >= az:
                if dr[0][1] + dr[1][0] < 0.0:
                    ay = -ay
                if dr[0][2] + dr[2][0] < 0.0:
                    az = -az
            elif ay >= ax and ay >= az:
                if dr[0][1] + dr[1][0] < 0.0:
                    ax = -ax
                if dr[1][2] + dr[2][1] < 0.0:
                    az = -az
            else:
                if dr[0][2] + dr[2][0] < 0.0:
                    ax = -ax
                if dr[1][2] + dr[2][1] < 0.0:
                    ay = -ay
            nm = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
            wx, wy, wz = (theta / dt) * ax / nm, (theta / dt) * ay / nm, (theta / dt) * az / nm
        else:
            sc = theta / (2.0 * math.sin(theta) * dt)
            wx = sc * (dr[2][1] - dr[1][2])
            wy = sc * (dr[0][2] - dr[2][0])
            wz = sc * (dr[1][0] - dr[0][1])
        out.append([wx, wy, wz])
    return out


def compute_robot_skeleton_fk(
    q: Sequence[float],
    root_pos: Sequence[float],
    root_rot_xyzw: Sequence[float],
    robot_profile: str = "g1_29dof",
) -> Dict[str, List[float]]:
    """Compute 3D world positions of key articulated robot landmarks for playback & visualization."""
    scale = 1.18 if robot_profile == "h2x_31dof" else 1.0
    rp: Vec3 = (float(root_pos[0]), float(root_pos[1]), float(root_pos[2]))
    rr: Mat3 = quat_xyzw_to_mat3(root_rot_xyzw)

    def _add(a: Vec3, b: Vec3) -> Vec3:
        return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

    # Legs (0..5 left, 6..11 right)
    pts: Dict[str, List[float]] = {"pelvis": [round(v, 4) for v in rp]}
    for side, base_i, sy in (("left", 0, 1.0), ("right", 6, -1.0)):
        hip_p = _add(rp, mat3_vec(rr, (0.0, sy * 0.08 * scale, -0.08 * scale)))
        r_leg = mat3_mul(rr, rot_axis("Y", float(q[base_i])))
        r_leg = mat3_mul(r_leg, rot_axis("X", float(q[base_i + 1])))
        r_leg = mat3_mul(r_leg, rot_axis("Z", float(q[base_i + 2])))
        knee_p = _add(hip_p, mat3_vec(r_leg, (0.0, 0.0, -0.32 * scale)))
        r_knee = mat3_mul(r_leg, rot_axis("Y", float(q[base_i + 3])))
        ankle_p = _add(knee_p, mat3_vec(r_knee, (0.0, 0.0, -0.30 * scale)))
        r_foot = mat3_mul(mat3_mul(r_knee, rot_axis("Y", float(q[base_i + 4]))), rot_axis("X", float(q[base_i + 5])))
        toe_p = _add(ankle_p, mat3_vec(r_foot, (0.11 * scale, 0.0, -0.04 * scale)))
        pts[f"{side}_hip"] = [round(v, 4) for v in hip_p]
        pts[f"{side}_knee"] = [round(v, 4) for v in knee_p]
        pts[f"{side}_ankle"] = [round(v, 4) for v in ankle_p]
        pts[f"{side}_toe"] = [round(v, 4) for v in toe_p]

    # Waist & Torso (12..14)
    r_torso = mat3_mul(rr, rot_axis("Z", float(q[12])))
    r_torso = mat3_mul(r_torso, rot_axis("X", float(q[13])))
    r_torso = mat3_mul(r_torso, rot_axis("Y", float(q[14])))
    torso_p = _add(rp, mat3_vec(r_torso, (0.0, 0.0, 0.28 * scale)))
    head_off = (0.0, 0.0, 0.42 * scale)
    if robot_profile == "h2x_31dof" and len(q) >= 31:
        r_neck = mat3_mul(mat3_mul(r_torso, rot_axis("Y", float(q[29]))), rot_axis("Z", float(q[30])))
        head_p = _add(torso_p, mat3_vec(r_neck, (0.0, 0.0, 0.14 * scale)))
    else:
        head_p = _add(rp, mat3_vec(r_torso, head_off))
    pts["torso"] = [round(v, 4) for v in torso_p]
    pts["head"] = [round(v, 4) for v in head_p]

    # Dual 7-DoF Arms (15..21 left, 22..28 right)
    for side, base_i, sy in (("left", 15, 1.0), ("right", 22, -1.0)):
        sh_p = _add(rp, mat3_vec(r_torso, (0.0, sy * 0.165 * scale, 0.29 * scale)))
        r_arm = mat3_mul(r_torso, rot_axis("Y", float(q[base_i])))
        r_arm = mat3_mul(r_arm, rot_axis("X", float(q[base_i + 1])))
        r_arm = mat3_mul(r_arm, rot_axis("Z", float(q[base_i + 2])))
        el_p = _add(sh_p, mat3_vec(r_arm, (0.0, 0.0, -0.185 * scale)))
        r_el = mat3_mul(r_arm, rot_axis("Y", float(q[base_i + 3])))
        wr_p = _add(el_p, mat3_vec(r_el, (0.185 * scale, 0.0, 0.0)))
        r_wr = mat3_mul(mat3_mul(mat3_mul(r_el, rot_axis("X", float(q[base_i + 4]))), rot_axis("Y", float(q[base_i + 5]))), rot_axis("Z", float(q[base_i + 6])))
        hand_p = _add(wr_p, mat3_vec(r_wr, (0.080 * scale, 0.0, 0.0)))
        pts[f"{side}_shoulder"] = [round(v, 4) for v in sh_p]
        pts[f"{side}_elbow"] = [round(v, 4) for v in el_p]
        pts[f"{side}_wrist"] = [round(v, 4) for v in wr_p]
        pts[f"{side}_hand"] = [round(v, 4) for v in hand_p]

    return pts


@dataclass(frozen=True)
class RetargetedMotion:
    clip_id: str
    robot_profile: str
    fps: float
    joint_names: Tuple[str, ...]
    joint_limits: Tuple[Tuple[float, float], ...]
    dof_pos: List[List[float]]
    dof_vel: List[List[float]]
    root_pos: List[List[float]]
    root_rot: List[List[float]]       # xyzw
    root_lin_vel: List[List[float]]
    root_ang_vel: List[List[float]]
    qa_report: Dict[str, Any]
    metadata: Dict[str, Any]

    def to_npz_dict(self) -> Dict[str, Tuple[Any, str]]:
        root_wxyz = [[r[3], r[0], r[1], r[2]] for r in self.root_rot]
        return {
            "fps": ([self.fps], "<f4"),
            "dof_pos": (self.dof_pos, "<f4"),
            "dof_vel": (self.dof_vel, "<f4"),
            "joint_pos": (self.dof_pos, "<f4"),
            "joint_vel": (self.dof_vel, "<f4"),
            "root_pos": (self.root_pos, "<f4"),
            "root_rot": (self.root_rot, "<f4"),
            "root_quat_wxyz": (root_wxyz, "<f4"),
            "root_lin_vel": (self.root_lin_vel, "<f4"),
            "root_ang_vel": (self.root_ang_vel, "<f4"),
            "joint_limits": ([[lo, hi] for lo, hi in self.joint_limits], "<f4"),
        }

    def save_npz(self, path: Union[str, Path]) -> Dict[str, Any]:
        return save_npz(path, self.to_npz_dict())

    def to_playback_payload(self) -> Dict[str, Any]:
        """Serialize trajectory + per-frame 3D FK skeleton + signed joint soft-limit utilization for browser viewer."""
        frames_fk = [
            compute_robot_skeleton_fk(self.dof_pos[t], self.root_pos[t], self.root_rot[t], self.robot_profile)
            for t in range(len(self.dof_pos))
        ]
        soft_scale = float(self.qa_report.get("soft_limit_ratio", 0.90))
        signed_soft_bounds = [
            [round(lo * soft_scale if lo < 0 else lo, 4), round(hi * soft_scale if hi > 0 else hi, 4)]
            for lo, hi in self.joint_limits
        ]
        return {
            "clip_id": self.clip_id,
            "robot_profile": self.robot_profile,
            "fps": round(self.fps, 3),
            "num_frames": len(self.dof_pos),
            "joint_names": list(self.joint_names),
            "joint_limits": [[round(lo, 4), round(hi, 4)] for lo, hi in self.joint_limits],
            "soft_signed_limits": signed_soft_bounds,
            "dof_pos": [[round(v, 4) for v in row] for row in self.dof_pos],
            "dof_vel": [[round(v, 3) for v in row] for row in self.dof_vel],
            "root_pos": [[round(v, 4) for v in row] for row in self.root_pos],
            "frames_fk": frames_fk,
            "qa_report": self.qa_report,
            "metadata": self.metadata,
        }


def _build_qa_report(
    clip_id: str,
    robot_profile: str,
    fps: float,
    dof_pos: List[List[float]],
    dof_vel: List[List[float]],
    root_rot: List[List[float]],
    specs: Tuple[Tuple[str, float, float, float], ...],
    safety_scale: float,
) -> Dict[str, Any]:
    d = len(specs)
    peak_q = [max(abs(row[j]) for row in dof_pos) for j in range(d)]
    abs_limits = [max(abs(lo), abs(hi)) for _, lo, hi, _ in specs]

    # Check BOTH central-difference velocity AND worst adjacent-frame step velocity per joint
    step_peak_vel = 0.0
    signed_errors: List[str] = []
    vel_errors: List[str] = []
    for j, (jname, lo, hi, vmax) in enumerate(specs):
        s_lo = lo * safety_scale if lo < 0 else lo
        s_hi = hi * safety_scale if hi > 0 else hi
        min_v = min(row[j] for row in dof_pos)
        max_v = max(row[j] for row in dof_pos)
        if min_v < s_lo - 1e-4 or max_v > s_hi + 1e-4:
            signed_errors.append(
                f"{jname} range [{min_v:.3f}, {max_v:.3f}] exceeds signed {safety_scale:.2f}x soft bounds [{s_lo:.3f}, {s_hi:.3f}]"
            )
        max_step_v = 0.0
        for t in range(1, len(dof_pos)):
            v_step = abs(dof_pos[t][j] - dof_pos[t - 1][j]) * fps
            if v_step > max_step_v:
                max_step_v = v_step
        if max_step_v > step_peak_vel:
            step_peak_vel = max_step_v
        if max_step_v > vmax * safety_scale + 1e-3:
            vel_errors.append(
                f"{jname} adjacent-step velocity {max_step_v:.2f} rad/s exceeds soft cap {vmax * safety_scale:.2f} rad/s"
            )

    peak_vel = max(step_peak_vel, max((abs(v) for row in dof_vel for v in row), default=0.0))
    worst_grav_z = max(-quat_xyzw_to_mat3(q)[2][2] for q in root_rot)

    descriptor = {
        "clip_id": clip_id,
        "robot_profile": robot_profile,
        "fps": fps,
        "num_frames": len(dof_pos),
        "max_abs_joint_pos_rad": peak_q,
        "joint_abs_limits_rad": abs_limits,
        "max_abs_joint_vel_rad_s": peak_vel,
        "worst_root_grav_z": worst_grav_z,
    }
    qa = audit_motion_clip(descriptor, soft_limit_ratio=safety_scale)
    qa["errors"].extend(signed_errors)
    qa["errors"].extend(vel_errors)
    qa["passed"] = len(qa["errors"]) == 0
    qa["peak_joint_vel_rad_s"] = round(peak_vel, 3)
    qa["worst_root_grav_z"] = round(worst_grav_z, 4)
    return qa


def retarget_bvh_clip(
    clip: BvhClip,
    robot_profile: str = "g1_29dof",
    target_fps: Optional[float] = 50.0,
    smooth_window: int = 5,
    safety_scale: float = 0.90,
    unit_scale: Optional[float] = None,
    clip_id: str = "bvh_retargeted",
) -> RetargetedMotion:
    """Retarget a parsed BvhClip to Unitree G1 (29-DoF) or H2-X (31-DoF)."""
    if robot_profile not in ROBOT_SPECS:
        raise ValueError(f"Unsupported robot_profile {robot_profile!r}; expected {sorted(ROBOT_SPECS)}")
    if not (0.1 <= float(safety_scale) <= 1.0):
        raise ValueError(f"safety_scale must be in [0.1, 1.0], got {safety_scale!r}")
    if smooth_window < 1 or smooth_window > 31 or smooth_window % 2 == 0:
        raise ValueError("smooth_window must be an odd integer in [1, 31].")

    specs = ROBOT_SPECS[robot_profile]
    dof = len(specs)
    bones = _map_bvh_bones(clip)
    pelvis_h = ROBOT_PELVIS_HEIGHT[robot_profile]

    raw_q: List[List[float]] = []
    raw_rp: List[List[float]] = []
    raw_rr: List[List[float]] = []

    p0, _ = clip.root_pose_robot(0, unit_scale=unit_scale)
    z_offset = pelvis_h - p0[2]

    for t in range(clip.num_frames):
        rp, rr = clip.root_pose_robot(t, unit_scale=unit_scale)
        raw_rp.append([rp[0] - p0[0], rp[1] - p0[1], rp[2] + z_offset])
        raw_rr.append(list(mat3_to_quat_xyzw(rr)))

        q = [0.0] * dof

        def _rot(canon: str) -> Mat3:
            ji = bones.get(canon)
            if ji is None:
                return mat3_identity()
            return clip.joint_local_rotation_robot(t, ji)

        def _rpy(canon: str) -> Vec3:
            return mat3_to_rpy(_rot(canon))

        # Left leg (0..5): hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
        lr_th, lp_th, ly_th = _rpy("left_thigh")
        _, lp_sh, _ = _rpy("left_shin")
        lr_ft, lp_ft, _ = _rpy("left_foot")
        q[0], q[1], q[2] = lp_th, lr_th, ly_th
        q[3] = max(0.0, lp_sh)
        q[4], q[5] = lp_ft, lr_ft

        # Right leg (6..11)
        rr_th, rp_th, ry_th = _rpy("right_thigh")
        _, rp_sh, _ = _rpy("right_shin")
        rr_ft, rp_ft, _ = _rpy("right_foot")
        q[6], q[7], q[8] = rp_th, rr_th, ry_th
        q[9] = max(0.0, rp_sh)
        q[10], q[11] = rp_ft, rr_ft

        # Waist (12..14): compose true 3D spine * chest rotation matrix before extracting angles
        r_waist = mat3_mul(_rot("spine"), _rot("chest"))
        wr, wp, wy = mat3_to_rpy(r_waist)
        q[12], q[13], q[14] = wy, wr, wp

        # Left arm (15..21): shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw
        lar, lap, lay = _rpy("left_upper_arm")
        _, lfp, _ = _rpy("left_forearm")
        lhr, lhp, lhy = _rpy("left_hand")
        q[15], q[16], q[17] = lap, lar + 0.15, lay
        q[18] = lfp
        q[19], q[20], q[21] = lhr, lhp, lhy

        # Right arm (22..28)
        rar, rap, ray = _rpy("right_upper_arm")
        _, rfp, _ = _rpy("right_forearm")
        rhr, rhp, rhy = _rpy("right_hand")
        q[22], q[23], q[24] = rap, rar - 0.15, ray
        q[25] = rfp
        q[26], q[27], q[28] = rhr, rhp, rhy

        # Optional H2-X 2-DoF neck (29..30): compose neck * head rotation matrix
        if dof == 31:
            r_nh = mat3_mul(_rot("neck"), _rot("head"))
            _, nh_p, nh_y = mat3_to_rpy(r_nh)
            q[29], q[30] = nh_p, nh_y

        raw_q.append(q)

    dst_fps = float(target_fps) if target_fps is not None else clip.fps
    if dst_fps < 30.0 or dst_fps > 100.0:
        raise ValueError(f"target_fps must be in [30, 100] Hz, got {dst_fps!r}")

    q_res, rp_res, rr_res = _resample_series(raw_q, raw_rp, raw_rr, clip.fps, dst_fps)
    q_sm = _smooth_triangular(q_res, smooth_window)
    rp_sm = _smooth_triangular(rp_res, smooth_window)
    q_clamped, pos_clamps, vel_clamps = _clamp_limits_and_slew(q_sm, specs, dst_fps, float(safety_scale))

    dof_vel = _finite_diff_vel(q_clamped, dst_fps)
    root_lin_vel = _finite_diff_vel(rp_sm, dst_fps)
    root_ang_vel = _root_ang_vel(rr_res, dst_fps)

    qa = _build_qa_report(clip_id, robot_profile, dst_fps, q_clamped, dof_vel, rr_res, specs, float(safety_scale))
    return RetargetedMotion(
        clip_id=clip_id,
        robot_profile=robot_profile,
        fps=dst_fps,
        joint_names=tuple(s[0] for s in specs),
        joint_limits=tuple((s[1], s[2]) for s in specs),
        dof_pos=q_clamped,
        dof_vel=dof_vel,
        root_pos=rp_sm,
        root_rot=rr_res,
        root_lin_vel=root_lin_vel,
        root_ang_vel=root_ang_vel,
        qa_report=qa,
        metadata={
            "source_format": "bvh",
            "robot_scope": "bipedal_research_and_static_display" if robot_profile == "h2x_31dof" else "g1_kinematic_and_sim_retargeting",
            "source_fps": round(clip.fps, 3),
            "source_frames": clip.num_frames,
            "detected_unit_scale": clip.detected_unit_scale if unit_scale is None else float(unit_scale),
            "mapped_bones": sorted(bones.keys()),
            "smooth_window": smooth_window,
            "pos_clamps_applied": pos_clamps,
            "vel_clamps_applied": vel_clamps,
        },
    )


def load_or_retarget_npz(
    path: Union[str, Path],
    robot_profile: Optional[str] = None,
    target_fps: Optional[float] = None,
    smooth_window: int = 1,
    safety_scale: float = 0.90,
    reclamp: bool = False,
) -> RetargetedMotion:
    """Load an existing .npz motion clip fail-closed and optionally retarget/resample/re-clamp it."""
    if not (0.1 <= float(safety_scale) <= 1.0):
        raise ValueError(f"safety_scale must be in [0.1, 1.0], got {safety_scale!r}")
    if smooth_window < 1 or smooth_window > 31 or smooth_window % 2 == 0:
        raise ValueError("smooth_window must be an odd integer in [1, 31].")

    p = Path(path)
    arrays = load_npz(p)

    q_raw = arrays.get("dof_pos") if "dof_pos" in arrays else arrays.get("joint_pos")
    if q_raw is None or not isinstance(q_raw, list) or not q_raw or not isinstance(q_raw[0], list):
        raise ValueError("NPZ file must contain a 2D 'dof_pos' or 'joint_pos' array of shape (T, D).")
    n_frames = len(q_raw)
    src_dof = len(q_raw[0])
    inferred_profile = "g1_29dof" if src_dof == 29 else ("h2x_31dof" if src_dof == 31 else None)
    profile = robot_profile or inferred_profile
    if profile not in ROBOT_SPECS:
        raise ValueError(f"Cannot determine robot_profile for {src_dof}-DoF NPZ; specify --robot g1_29dof or h2x_31dof.")

    specs = ROBOT_SPECS[profile]
    dst_dof = len(specs)

    fps_raw = arrays.get("fps")
    if fps_raw is None:
        src_fps = 50.0
    else:
        src_fps = float(fps_raw[0]) if isinstance(fps_raw, list) else float(fps_raw)
        if not math.isfinite(src_fps) or src_fps <= 0.0 or src_fps > 1000.0:
            raise ValueError(f"Invalid fps in NPZ archive: {src_fps!r}")

    # Map source DoF -> target DoF (e.g. G1 29-DoF <-> H2-X 31-DoF cleanly pads/trims neck)
    mapped_q: List[List[float]] = []
    for row in q_raw:
        if len(row) == dst_dof:
            mapped_q.append([float(v) for v in row])
        elif len(row) == 29 and dst_dof == 31:
            mapped_q.append([float(v) for v in row] + [0.0, 0.0])
        elif len(row) == 31 and dst_dof == 29:
            mapped_q.append([float(v) for v in row[:29]])
        else:
            raise ValueError(f"Incompatible source DoF {len(row)} for target profile {profile} ({dst_dof}-DoF).")

    pelvis_h = ROBOT_PELVIS_HEIGHT[profile]
    if "root_pos" in arrays:
        rp_raw = arrays["root_pos"]
        if not isinstance(rp_raw, list) or len(rp_raw) != n_frames or any(not isinstance(r, list) or len(r) != 3 for r in rp_raw):
            raise ValueError(f"NPZ 'root_pos' must have shape ({n_frames}, 3).")
        root_pos = [[float(c) for c in row] for row in rp_raw]
    else:
        root_pos = [[0.0, 0.0, pelvis_h] for _ in range(n_frames)]

    if "root_rot" in arrays:
        rr_raw = arrays["root_rot"]
        if not isinstance(rr_raw, list) or len(rr_raw) != n_frames or any(not isinstance(r, list) or len(r) != 4 for r in rr_raw):
            raise ValueError(f"NPZ 'root_rot' must have shape ({n_frames}, 4).")
        root_rot = [[float(c) for c in row] for row in rr_raw]
    elif "root_quat_wxyz" in arrays:
        rw_raw = arrays["root_quat_wxyz"]
        if not isinstance(rw_raw, list) or len(rw_raw) != n_frames or any(not isinstance(r, list) or len(r) != 4 for r in rw_raw):
            raise ValueError(f"NPZ 'root_quat_wxyz' must have shape ({n_frames}, 4).")
        root_rot = [[float(r[1]), float(r[2]), float(r[3]), float(r[0])] for r in rw_raw]
    else:
        root_rot = [[0.0, 0.0, 0.0, 1.0] for _ in range(n_frames)]

    for t_i, q_r in enumerate(root_rot):
        qn = math.sqrt(q_r[0] ** 2 + q_r[1] ** 2 + q_r[2] ** 2 + q_r[3] ** 2)
        if not math.isfinite(qn) or abs(qn - 1.0) > 0.05:
            raise ValueError(f"Non-unit root quaternion at frame {t_i}: norm={qn:.4f}")

    dst_fps = float(target_fps) if target_fps is not None else src_fps
    if target_fps is not None and (dst_fps < 30.0 or dst_fps > 100.0):
        raise ValueError(f"target_fps must be in [30, 100] Hz, got {dst_fps!r}")
    q_res, rp_res, rr_res = _resample_series(mapped_q, root_pos, root_rot, src_fps, dst_fps)
    q_sm = _smooth_triangular(q_res, smooth_window) if smooth_window > 1 else q_res
    pos_clamps, vel_clamps = 0, 0
    if reclamp or smooth_window > 1 or dst_fps != src_fps or src_dof != dst_dof:
        q_final, pos_clamps, vel_clamps = _clamp_limits_and_slew(q_sm, specs, dst_fps, float(safety_scale))
    else:
        q_final = q_sm

    dof_vel = _finite_diff_vel(q_final, dst_fps)
    root_lin_vel = _finite_diff_vel(rp_res, dst_fps)
    root_ang_vel = _root_ang_vel(rr_res, dst_fps)
    qa = _build_qa_report(p.stem, profile, dst_fps, q_final, dof_vel, rr_res, specs, float(safety_scale))
    return RetargetedMotion(
        clip_id=p.stem,
        robot_profile=profile,
        fps=dst_fps,
        joint_names=tuple(s[0] for s in specs),
        joint_limits=tuple((s[1], s[2]) for s in specs),
        dof_pos=q_final,
        dof_vel=dof_vel,
        root_pos=rp_res,
        root_rot=rr_res,
        root_lin_vel=root_lin_vel,
        root_ang_vel=root_ang_vel,
        qa_report=qa,
        metadata={
            "source_format": "npz",
            "source_fps": round(src_fps, 3),
            "source_dof": src_dof,
            "smooth_window": smooth_window,
            "pos_clamps_applied": pos_clamps,
            "vel_clamps_applied": vel_clamps,
        },
    )


def retarget_file(
    input_path: Union[str, Path],
    robot_profile: str = "g1_29dof",
    target_fps: Optional[float] = 50.0,
    smooth_window: int = 5,
    safety_scale: float = 0.90,
    unit_scale: Optional[float] = None,
) -> RetargetedMotion:
    p = Path(input_path)
    ext = p.suffix.lower()
    if ext == ".bvh":
        clip = parse_bvh_file(p)
        return retarget_bvh_clip(
            clip,
            robot_profile=robot_profile,
            target_fps=target_fps,
            smooth_window=smooth_window,
            safety_scale=safety_scale,
            unit_scale=unit_scale,
            clip_id=p.stem,
        )
    if ext == ".npz":
        return load_or_retarget_npz(
            p,
            robot_profile=robot_profile,
            target_fps=target_fps,
            smooth_window=smooth_window,
            safety_scale=safety_scale,
            reclamp=True,
        )
    raise ValueError(f"Unsupported motion input format {ext!r}; expected .bvh or .npz.")
