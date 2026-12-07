"""Fail-closed 0.90x soft joint-limit & stability kinematic QA auditor for humanoid motion descriptors."""

from __future__ import annotations

import math
from typing import Any, Dict, List

SUPPORTED_PROFILES: Dict[str, int] = {
    "g1_29dof": 29,
    "h2x_31dof": 31,
}


def _is_finite_real(val: Any) -> bool:
    return (not isinstance(val, bool)) and isinstance(val, (int, float)) and math.isfinite(float(val))


def audit_motion_clip(
    clip: Dict[str, Any],
    soft_limit_ratio: float = 0.90,
    max_joint_vel_rad_s: float = 12.0,
    min_root_grav_z: float = -0.45,
) -> Dict[str, Any]:
    """Audit a retargeted humanoid motion descriptor fail-closed against 0.90x soft limits."""
    errors: List[str] = []
    if not isinstance(clip, dict):
        return {"clip_id": "unknown", "robot_profile": "", "passed": False, "soft_limit_ratio": soft_limit_ratio, "errors": ["Clip entry must be a JSON object"]}

    clip_id = str(clip.get("clip_id", "unknown"))
    profile = str(clip.get("robot_profile", ""))
    if profile not in SUPPORTED_PROFILES:
        errors.append(f"Unsupported robot_profile {profile!r}; expected one of {sorted(SUPPORTED_PROFILES)}")
        expected_dof = 0
    else:
        expected_dof = SUPPORTED_PROFILES[profile]

    fps = clip.get("fps")
    if not _is_finite_real(fps) or float(fps) < 30.0 or float(fps) > 100.0:
        errors.append(f"fps must be a finite number in [30, 100], got {fps!r}")

    frames = clip.get("num_frames")
    if isinstance(frames, bool) or not isinstance(frames, int) or frames < 10:
        errors.append(f"num_frames must be an integer >= 10, got {frames!r}")

    peak_q = clip.get("max_abs_joint_pos_rad", [])
    limits = clip.get("joint_abs_limits_rad", [])
    if expected_dof > 0:
        if not isinstance(peak_q, list) or not isinstance(limits, list) or len(peak_q) != expected_dof or len(limits) != expected_dof:
            errors.append(f"Expected {expected_dof}-DOF lists for max_abs_joint_pos_rad and joint_abs_limits_rad")
        else:
            for idx, (q, lim) in enumerate(zip(peak_q, limits)):
                if not (_is_finite_real(q) and _is_finite_real(lim)) or float(lim) <= 0.0:
                    errors.append(f"Joint {idx} has non-finite or non-positive limit")
                    continue
                soft_bound = float(lim) * soft_limit_ratio
                if abs(float(q)) > soft_bound:
                    errors.append(f"Joint {idx} peak |{float(q):.3f}| exceeds {soft_limit_ratio:.2f}x soft limit ({soft_bound:.3f} rad)")

    peak_vel = clip.get("max_abs_joint_vel_rad_s")
    if not _is_finite_real(peak_vel) or float(peak_vel) < 0.0:
        errors.append(f"Invalid max_abs_joint_vel_rad_s: {peak_vel!r}")
    elif float(peak_vel) > max_joint_vel_rad_s:
        errors.append(f"Peak joint velocity {float(peak_vel):.2f} rad/s exceeds safe cap {max_joint_vel_rad_s:.2f} rad/s")

    worst_grav_z = clip.get("worst_root_grav_z")
    if not _is_finite_real(worst_grav_z):
        errors.append(f"Invalid worst_root_grav_z: {worst_grav_z!r}")
    else:
        gz = float(worst_grav_z)
        if gz < -1.0 or gz > 1.0:
            errors.append(f"Normalized gravity component worst_root_grav_z={gz:.3f} outside valid unit range [-1.0, 1.0]")
        elif gz > min_root_grav_z:
            errors.append(f"Root tilt worst_root_grav_z={gz:.3f} exceeds stability threshold {min_root_grav_z:.3f}")

    return {
        "clip_id": clip_id,
        "robot_profile": profile,
        "passed": len(errors) == 0,
        "soft_limit_ratio": soft_limit_ratio,
        "errors": errors,
    }
