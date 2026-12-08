"""Humanoid Motion Retargeting (BVH/NPZ -> Unitree G1/H2-X), 0.90x QA, Clustering & Playback Viewer (v2.0.0)."""

from .bvh_parser import BvhClip, BvhJoint, parse_bvh_file, parse_bvh_text
from .clustering import cluster_motion_descriptors
from .kinematic_qa import SUPPORTED_PROFILES, audit_motion_clip
from .npy_io import decode_npy, encode_npy, load_npz, save_npz
from .playback_server import create_playback_http_server, export_playback_html, render_playback_html
from .retargeter import (
    G1_29DOF_SPECS,
    H2X_31DOF_SPECS,
    ROBOT_SPECS,
    RetargetedMotion,
    compute_robot_skeleton_fk,
    default_sample_bvh_path,
    load_or_retarget_npz,
    retarget_bvh_clip,
    retarget_file,
)
from .visualizer import export_cluster_html

__version__ = "2.0.1"

__all__ = [
    "__version__",
    "SUPPORTED_PROFILES",
    "audit_motion_clip",
    "cluster_motion_descriptors",
    "export_cluster_html",
    "BvhClip",
    "BvhJoint",
    "parse_bvh_text",
    "parse_bvh_file",
    "encode_npy",
    "decode_npy",
    "save_npz",
    "load_npz",
    "G1_29DOF_SPECS",
    "H2X_31DOF_SPECS",
    "ROBOT_SPECS",
    "RetargetedMotion",
    "default_sample_bvh_path",
    "compute_robot_skeleton_fk",
    "retarget_bvh_clip",
    "load_or_retarget_npz",
    "retarget_file",
    "render_playback_html",
    "export_playback_html",
    "create_playback_http_server",
]
