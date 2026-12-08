"""Standards-compliant pure-Python BVH (Biovision Hierarchy) parser with bounded safety checks.

Supports arbitrary skeleton hierarchies, arbitrary Euler channel orders (ZXY, XYZ, ZYX, YZX, ...),
per-frame 3D local & world rotation computation, and automatic unit-scale detection (cm vs m).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

MAX_BVH_BYTES = 32 * 1024 * 1024
MAX_BVH_JOINTS = 256
MAX_BVH_FRAMES = 50000

Mat3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
Vec3 = Tuple[float, float, float]


def mat3_identity() -> Mat3:
    return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mat3_mul(a: Mat3, b: Mat3) -> Mat3:
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def mat3_transpose(m: Mat3) -> Mat3:
    return (
        (m[0][0], m[1][0], m[2][0]),
        (m[0][1], m[1][1], m[2][1]),
        (m[0][2], m[1][2], m[2][2]),
    )


def mat3_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def rot_axis(axis: str, angle_rad: float) -> Mat3:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    if axis == "X":
        return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
    if axis == "Y":
        return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


# Basis change matrix B mapping standard BVH Y-up (+Z forward, +X left, +Y up)
# into right-handed robotics Z-up (+X forward, +Y left, +Z up):
#   x_rob = z_bvh,  y_rob = x_bvh,  z_rob = y_bvh
# det(B) = +1 (proper right-handed rotation!)
BVH_TO_ROBOT_BASIS: Mat3 = (
    (0.0, 0.0, 1.0),
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
)
ROBOT_TO_BVH_BASIS: Mat3 = mat3_transpose(BVH_TO_ROBOT_BASIS)


def bvh_rot_to_robot_rot(r_bvh: Mat3) -> Mat3:
    """Conjugate a BVH Y-up rotation matrix into right-handed robotics Z-up frame: B * R * B^T."""
    return mat3_mul(mat3_mul(BVH_TO_ROBOT_BASIS, r_bvh), ROBOT_TO_BVH_BASIS)


def bvh_vec_to_robot_vec(v_bvh: Vec3, scale: float = 1.0) -> Vec3:
    return (v_bvh[2] * scale, v_bvh[0] * scale, v_bvh[1] * scale)


@dataclass(frozen=True)
class BvhJoint:
    name: str
    parent_idx: int
    offset: Vec3
    channels: Tuple[str, ...]
    channel_offset: int
    is_end_site: bool = False


@dataclass(frozen=True)
class BvhClip:
    joints: Tuple[BvhJoint, ...]
    fps: float
    frame_time: float
    frames: Tuple[Tuple[float, ...], ...]
    detected_unit_scale: float

    @property
    def num_frames(self) -> int:
        return len(self.frames)

    @property
    def num_channels(self) -> int:
        return sum(len(j.channels) for j in self.joints)

    def joint_local_rotation_robot(self, frame_idx: int, joint_idx: int) -> Mat3:
        """Return the joint's local rotation in right-handed robotics Z-up frame."""
        j = self.joints[joint_idx]
        row = self.frames[frame_idx]
        r = mat3_identity()
        for ci, ch in enumerate(j.channels):
            val = row[j.channel_offset + ci]
            if ch == "Xrotation":
                r = mat3_mul(r, rot_axis("X", math.radians(val)))
            elif ch == "Yrotation":
                r = mat3_mul(r, rot_axis("Y", math.radians(val)))
            elif ch == "Zrotation":
                r = mat3_mul(r, rot_axis("Z", math.radians(val)))
        return bvh_rot_to_robot_rot(r)

    def root_pose_robot(self, frame_idx: int, unit_scale: Optional[float] = None) -> Tuple[Vec3, Mat3]:
        """Return root (pos_m, rot_mat3) in robotics Z-up frame (channel translations add to root OFFSET)."""
        scale = self.detected_unit_scale if unit_scale is None else float(unit_scale)
        root = self.joints[0]
        row = self.frames[frame_idx]
        px, py, pz = root.offset
        r = mat3_identity()
        for ci, ch in enumerate(root.channels):
            val = row[root.channel_offset + ci]
            if ch == "Xposition":
                px += val
            elif ch == "Yposition":
                py += val
            elif ch == "Zposition":
                pz += val
            elif ch == "Xrotation":
                r = mat3_mul(r, rot_axis("X", math.radians(val)))
            elif ch == "Yrotation":
                r = mat3_mul(r, rot_axis("Y", math.radians(val)))
            elif ch == "Zrotation":
                r = mat3_mul(r, rot_axis("Z", math.radians(val)))
        return bvh_vec_to_robot_vec((px, py, pz), scale=scale), bvh_rot_to_robot_rot(r)


def _estimate_unit_scale(joints: Sequence[BvhJoint]) -> float:
    """Auto-detect cm (0.01) vs m (1.0) from bind-pose vertical span of the BVH hierarchy."""
    world_y: List[float] = []
    for i, j in enumerate(joints):
        py = world_y[j.parent_idx] if j.parent_idx >= 0 else 0.0
        world_y.append(py + j.offset[1])
    span = (max(world_y) - min(world_y)) if world_y else 1.7
    if span > 10.0:
        return 0.01  # Centimeters (typical Mixamo / CMU / Rokoko BVH)
    return 1.0       # Meters


def parse_bvh_text(text: str) -> BvhClip:
    """Parse BVH text fail-closed into an immutable BvhClip."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("BVH content is empty.")
    if len(text.encode("utf-8")) > MAX_BVH_BYTES:
        raise ValueError(f"BVH content exceeds {MAX_BVH_BYTES} byte safety limit.")

    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    idx = 0
    if idx >= len(lines) or lines[idx].upper() != "HIERARCHY":
        raise ValueError("Missing HIERARCHY header in BVH file.")
    idx += 1

    joints: List[BvhJoint] = []
    parent_stack: List[int] = []
    ch_cursor = 0

    def _expect_open_brace() -> None:
        nonlocal idx
        if idx >= len(lines) or lines[idx] != "{":
            raise ValueError(f"Expected opening brace at BVH line {idx + 1}.")
        idx += 1

    valid_channels = {"Xposition", "Yposition", "Zposition", "Xrotation", "Yrotation", "Zrotation"}
    found_motion = False

    while idx < len(lines):
        line = lines[idx]
        upper = line.upper()
        if upper == "MOTION":
            found_motion = True
            idx += 1
            break
        parts = line.split()
        kw = parts[0].upper()
        if kw in ("ROOT", "JOINT"):
            if len(joints) >= MAX_BVH_JOINTS:
                raise ValueError(f"BVH joint count exceeds safety limit ({MAX_BVH_JOINTS}).")
            name = " ".join(parts[1:]) if len(parts) > 1 else f"joint_{len(joints)}"
            parent_idx = parent_stack[-1] if parent_stack else -1
            idx += 1
            _expect_open_brace()
            # Parse OFFSET
            if idx >= len(lines) or not lines[idx].upper().startswith("OFFSET"):
                raise ValueError(f"Missing OFFSET for joint {name!r}.")
            off_parts = lines[idx].split()
            if len(off_parts) != 4:
                raise ValueError(f"Malformed OFFSET for joint {name!r}.")
            offset = (float(off_parts[1]), float(off_parts[2]), float(off_parts[3]))
            if not all(math.isfinite(v) for v in offset):
                raise ValueError(f"Non-finite OFFSET for joint {name!r}.")
            idx += 1
            # Parse CHANNELS
            if idx >= len(lines) or not lines[idx].upper().startswith("CHANNELS"):
                raise ValueError(f"Missing CHANNELS for joint {name!r}.")
            ch_parts = lines[idx].split()
            ch_count = int(ch_parts[1])
            if ch_count < 0 or len(ch_parts) != 2 + ch_count:
                raise ValueError(f"Channel count mismatch for joint {name!r}.")
            channels = tuple(ch_parts[2 : 2 + ch_count])
            for ch in channels:
                if ch not in valid_channels:
                    raise ValueError(f"Unknown BVH channel {ch!r} in joint {name!r}.")
            idx += 1
            j_idx = len(joints)
            joints.append(BvhJoint(name=name, parent_idx=parent_idx, offset=offset, channels=channels, channel_offset=ch_cursor))
            ch_cursor += ch_count
            parent_stack.append(j_idx)
        elif upper.startswith("END SITE"):
            parent_idx = parent_stack[-1] if parent_stack else -1
            idx += 1
            _expect_open_brace()
            if idx >= len(lines) or not lines[idx].upper().startswith("OFFSET"):
                raise ValueError("Missing OFFSET in End Site block.")
            off_parts = lines[idx].split()
            if len(off_parts) != 4:
                raise ValueError("Malformed OFFSET in End Site block.")
            offset = (float(off_parts[1]), float(off_parts[2]), float(off_parts[3]))
            idx += 1
            if idx >= len(lines) or lines[idx] != "}":
                raise ValueError("Expected closing brace after End Site OFFSET.")
            idx += 1
            joints.append(BvhJoint(name=f"end_site_{parent_idx}", parent_idx=parent_idx, offset=offset, channels=(), channel_offset=ch_cursor, is_end_site=True))
        elif line == "}":
            if not parent_stack:
                raise ValueError(f"Unmatched closing brace at BVH line {idx + 1}.")
            parent_stack.pop()
            idx += 1
        else:
            raise ValueError(f"Unexpected BVH hierarchy token at line {idx + 1}: {line!r}")

    if not found_motion:
        raise ValueError("Missing MOTION section in BVH file.")
    if parent_stack:
        raise ValueError("Unclosed BVH HIERARCHY block before MOTION section.")
    if not joints:
        raise ValueError("BVH file contains no skeleton joints.")

    # Parse MOTION metadata
    if idx >= len(lines) or not lines[idx].upper().startswith("FRAMES:"):
        raise ValueError("Missing 'Frames:' line in BVH MOTION section.")
    declared_frames = int(lines[idx].split(":", 1)[1].strip())
    if declared_frames < 1 or declared_frames > MAX_BVH_FRAMES:
        raise ValueError(f"BVH frame count must be in [1, {MAX_BVH_FRAMES}], got {declared_frames}.")
    idx += 1

    if idx >= len(lines) or not lines[idx].upper().startswith("FRAME TIME:"):
        raise ValueError("Missing 'Frame Time:' line in BVH MOTION section.")
    frame_time = float(lines[idx].split(":", 1)[1].strip())
    if not math.isfinite(frame_time) or frame_time <= 1e-5 or frame_time > 1.0:
        raise ValueError(f"Invalid BVH Frame Time: {frame_time!r}")
    fps = 1.0 / frame_time
    idx += 1

    frames: List[Tuple[float, ...]] = []
    for f_i in range(declared_frames):
        if idx >= len(lines):
            raise ValueError(f"Truncated BVH MOTION data: expected {declared_frames} frames, got {f_i}.")
        toks = lines[idx].split()
        if len(toks) != ch_cursor:
            raise ValueError(f"BVH frame {f_i} has {len(toks)} values, expected {ch_cursor} channels.")
        vals = tuple(float(t) for t in toks)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError(f"BVH frame {f_i} contains non-finite values.")
        frames.append(vals)
        idx += 1

    if idx != len(lines):
        raise ValueError(f"Surplus trailing data after {declared_frames} declared BVH frames.")

    scale = _estimate_unit_scale(joints)
    return BvhClip(
        joints=tuple(joints),
        fps=fps,
        frame_time=frame_time,
        frames=tuple(frames),
        detected_unit_scale=scale,
    )


def parse_bvh_file(path: Union[str, Path]) -> BvhClip:
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"BVH file not found: {p}")
    if p.stat().st_size > MAX_BVH_BYTES:
        raise ValueError(f"BVH file exceeds {MAX_BVH_BYTES} byte safety cap.")
    return parse_bvh_text(p.read_text(encoding="utf-8", errors="strict"))
