"""CLI for 0.90x descriptor QA and deterministic motion clustering."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from .clustering import cluster_motion_descriptors
from .visualizer import export_cluster_html


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Run 0.90x kinematic QA and deterministic clustering on motion descriptors.")
    parser.add_argument("--input", type=Path, required=True, help="Path to motion descriptors JSON")
    parser.add_argument("--k", type=int, default=4, help="Number of clusters")
    parser.add_argument("--html-out", type=Path, default=None, help="Optional static HTML scatter-plot output")
    parser.add_argument("--strict", action="store_true", help="Exit with code 1 if any clip fails 0.90x kinematic QA")
    args = parser.parse_args(argv)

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


if __name__ == "__main__":
    sys.exit(main())
