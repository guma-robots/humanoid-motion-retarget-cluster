"""CLI for BVH/NPZ -> Unitree G1/H2-X retargeting, MuJoCo .npz export, playback server & clustering (v2.0.0)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from . import __version__
from .clustering import cluster_motion_descriptors
from .playback_server import create_playback_http_server, export_playback_html
from .retargeter import default_sample_bvh_path, load_or_retarget_npz, retarget_file
from .visualizer import export_cluster_html

SUBCOMMANDS = {"retarget", "inspect", "serve", "cluster"}


def _run_cluster(args: argparse.Namespace) -> int:
    try:
        clips = json.loads(args.input.read_text(encoding="utf-8"))
        if not isinstance(clips, list):
            raise ValueError("Input JSON root must be a list of motion descriptor objects")
        report = cluster_motion_descriptors(clips, k=args.k)
        if args.html_out is not None:
            report["html_export"] = export_cluster_html(report, args.html_out)
    except (ValueError, json.JSONDecodeError, OSError) as exc:
        err_report = {
            "schema": "guma_motion_cluster_report/1.0.0",
            "passed": False,
            "error": str(exc),
        }
        print(json.dumps(err_report, indent=2))
        return 1
    print(json.dumps(report, indent=2))
    if args.strict and report["qa_failed_count"] > 0:
        return 1
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)

    # 100% backward compatibility with v1.0.0: `motion-cluster-cli --input ... --k 4 --strict`
    if raw_argv and raw_argv[0] not in SUBCOMMANDS and raw_argv[0] not in ("-h", "--help", "--version"):
        legacy = argparse.ArgumentParser(description="Run 0.90x kinematic QA and deterministic clustering on motion descriptors.")
        legacy.add_argument("--input", type=Path, required=True, help="Path to motion descriptors JSON")
        legacy.add_argument("--k", type=int, default=4, help="Number of clusters")
        legacy.add_argument("--html-out", type=Path, default=None, help="Optional static HTML scatter-plot output")
        legacy.add_argument("--strict", action="store_true", help="Exit with code 1 if any clip fails 0.90x kinematic QA")
        return _run_cluster(legacy.parse_args(raw_argv))

    parser = argparse.ArgumentParser(
        prog="motion-retarget",
        description="BVH/NPZ -> Unitree G1 (29-DoF) / H2-X (31-DoF) kinematic retargeter, MuJoCo/mjlab .npz exporter, browser playback heatmap & clustering.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_ret = sub.add_parser("retarget", help="Retarget a .bvh or .npz motion file to Unitree G1 (29-DoF) or H2-X (31-DoF) and export MuJoCo-compatible .npz.")
    p_ret.add_argument("--input", type=Path, default=None, help="Input .bvh or .npz path (defaults to bundled sample_walk_wave.bvh)")
    p_ret.add_argument("--robot", choices=["g1_29dof", "h2x_31dof"], default="g1_29dof", help="Target Unitree humanoid profile (default: g1_29dof)")
    p_ret.add_argument("--out", type=Path, required=True, help="Output .npz path (unitree_rl_mjlab / MuJoCo compatible)")
    p_ret.add_argument("--fps", type=float, default=50.0, help="Target output FPS in [30, 100] (default: 50.0)")
    p_ret.add_argument("--smooth-window", type=int, default=5, help="Odd zero-phase smoothing window in [1, 31] (default: 5)")
    p_ret.add_argument("--safety-scale", type=float, default=0.90, help="Soft joint limit scale in [0.1, 1.0] (default: 0.90)")
    p_ret.add_argument("--unit-scale", type=float, default=None, help="Override BVH unit scale (e.g. 0.01 for cm, 1.0 for m; auto-detected by default)")
    p_ret.add_argument("--html-out", type=Path, default=None, help="Optional standalone HTML5 skeleton playback + 0.90x heatmap report")
    p_ret.add_argument("--strict", action="store_true", help="Exit non-zero if 0.90x QA fails")

    p_ins = sub.add_parser("inspect", help="Inspect a retargeted .npz motion clip and run 0.90x kinematic QA.")
    p_ins.add_argument("--input", type=Path, required=True, help="Path to .npz motion clip")
    p_ins.add_argument("--robot", choices=["g1_29dof", "h2x_31dof"], default=None, help="Optional robot profile override")
    p_ins.add_argument("--safety-scale", type=float, default=0.90, help="Soft limit scale for QA (default: 0.90)")
    p_ins.add_argument("--strict", action="store_true", help="Exit non-zero if QA fails")

    p_srv = sub.add_parser("serve", help="Start interactive browser skeleton playback & 0.90x joint-limit heatmap server.")
    p_srv.add_argument("--input", type=Path, default=None, help="Input .bvh or .npz path (defaults to bundled sample_walk_wave.bvh)")
    p_srv.add_argument("--robot", choices=["g1_29dof", "h2x_31dof"], default=None, help="Robot profile override (auto-inferred for .npz; defaults to g1_29dof for .bvh)")
    p_srv.add_argument("--fps", type=float, default=50.0, help="Resample FPS when loading .bvh (default: 50.0)")
    p_srv.add_argument("--host", type=str, default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    p_srv.add_argument("--port", type=int, default=8770, help="HTTP port (default: 8770)")

    p_clu = sub.add_parser("cluster", help="Run 0.90x kinematic QA and deterministic clustering on motion descriptors JSON.")
    p_clu.add_argument("--input", type=Path, required=True, help="Path to motion descriptors JSON")
    p_clu.add_argument("--k", type=int, default=4, help="Number of clusters")
    p_clu.add_argument("--html-out", type=Path, default=None, help="Optional static HTML scatter-plot output")
    p_clu.add_argument("--strict", action="store_true", help="Exit with code 1 if any clip fails 0.90x kinematic QA")

    args = parser.parse_args(raw_argv)

    try:
        if args.cmd == "cluster":
            return _run_cluster(args)

        if args.cmd == "retarget":
            src = args.input if args.input is not None else default_sample_bvh_path()
            motion = retarget_file(
                src,
                robot_profile=args.robot,
                target_fps=args.fps,
                smooth_window=args.smooth_window,
                safety_scale=args.safety_scale,
                unit_scale=args.unit_scale,
            )
            npz_info = motion.save_npz(args.out)
            res = {
                "passed": bool(motion.qa_report["passed"]),
                "clip_id": motion.clip_id,
                "robot_profile": motion.robot_profile,
                "fps": motion.fps,
                "num_frames": len(motion.dof_pos),
                "npz_export": npz_info,
                "qa_report": motion.qa_report,
                "metadata": motion.metadata,
            }
            if args.html_out is not None:
                res["html_export"] = export_playback_html(motion, args.html_out)
            print(json.dumps(res, indent=2, ensure_ascii=True, allow_nan=False))
            return 0 if (not args.strict or res["passed"]) else 1

        if args.cmd == "inspect":
            motion = load_or_retarget_npz(
                args.input,
                robot_profile=args.robot,
                safety_scale=args.safety_scale,
                reclamp=False,
            )
            res = {
                "passed": bool(motion.qa_report["passed"]),
                "clip_id": motion.clip_id,
                "robot_profile": motion.robot_profile,
                "fps": motion.fps,
                "num_frames": len(motion.dof_pos),
                "duration_s": round(len(motion.dof_pos) / motion.fps, 3),
                "qa_report": motion.qa_report,
                "metadata": motion.metadata,
            }
            print(json.dumps(res, indent=2, ensure_ascii=True, allow_nan=False))
            return 0 if (not args.strict or res["passed"]) else 1

        if args.cmd == "serve":
            src = args.input if args.input is not None else default_sample_bvh_path()
            if src.suffix.lower() == ".npz":
                motion = load_or_retarget_npz(src, robot_profile=args.robot, reclamp=False)
            else:
                motion = retarget_file(src, robot_profile=args.robot or "g1_29dof", target_fps=args.fps)
            srv = create_playback_http_server(motion, host=args.host, port=args.port)
            print(f"Humanoid Motion Retarget Playback Server listening on http://{args.host}:{args.port} ({motion.clip_id}, {motion.robot_profile})", flush=True)
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                srv.server_close()
            return 0

        return 2
    except (ValueError, OSError) as exc:
        print(json.dumps({"passed": False, "error": str(exc)}, indent=2, ensure_ascii=True))
        return 1


if __name__ == "__main__":
    sys.exit(main())
