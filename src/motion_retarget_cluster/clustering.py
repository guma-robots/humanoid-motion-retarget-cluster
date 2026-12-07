"""Zero-dependency deterministic motion descriptor clustering and 2D PCA projection."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Sequence, Tuple

from .kinematic_qa import audit_motion_clip

FEATURE_KEYS: Tuple[str, ...] = (
    "upper_body_energy",
    "lower_body_energy",
    "cadence_hz",
    "left_right_symmetry",
    "stability_margin",
)


def _extract_feature_matrix(clips: Sequence[Dict[str, Any]]) -> List[List[float]]:
    mat: List[List[float]] = []
    for idx, c in enumerate(clips):
        if not isinstance(c, dict):
            raise ValueError(f"clips[{idx}] must be an object")
        feats = c.get("features")
        if not isinstance(feats, dict):
            raise ValueError(f"clips[{idx}] missing 'features' object")
        row: List[float] = []
        for k in FEATURE_KEYS:
            if k not in feats:
                raise ValueError(f"clips[{idx}] missing feature key {k!r}")
            v = feats[k]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                raise ValueError(f"clips[{idx}].features[{k!r}] must be a finite number, got {v!r}")
            row.append(float(v))
        mat.append(row)
    return mat


def _zscore(mat: List[List[float]]) -> List[List[float]]:
    n = len(mat)
    d = len(mat[0])
    out = [[0.0] * d for _ in range(n)]
    for j in range(d):
        mean = sum(mat[i][j] for i in range(n)) / n
        var = sum((mat[i][j] - mean) ** 2 for i in range(n)) / max(1, n)
        std = math.sqrt(var) if var > 1e-12 else 1.0
        for i in range(n):
            out[i][j] = (mat[i][j] - mean) / std
    return out


def _sq_dist(a: Sequence[float], b: Sequence[float]) -> float:
    return sum((x - y) ** 2 for x, y in zip(a, b))


def _kmeans_deterministic(points: List[List[float]], k: int, max_iter: int = 40) -> List[int]:
    n = len(points)
    d = len(points[0])
    k = max(1, min(k, n))
    order = sorted(range(n), key=lambda idx: sum(v * v for v in points[idx]))
    centroids = [list(points[order[(i * n) // k]]) for i in range(k)]
    labels = [0] * n

    for _ in range(max_iter):
        changed = False
        for i, pt in enumerate(points):
            best = min(range(k), key=lambda c: _sq_dist(pt, centroids[c]))
            if best != labels[i]:
                labels[i] = best
                changed = True
        for c in range(k):
            members = [points[i] for i in range(n) if labels[i] == c]
            if members:
                centroids[c] = [sum(m[j] for m in members) / len(members) for j in range(d)]
        if not changed:
            break
    return labels


def _pca_2d(points: List[List[float]]) -> List[Tuple[float, float]]:
    n = len(points)
    d = len(points[0])
    cov = [[0.0] * d for _ in range(d)]
    for i in range(d):
        for j in range(d):
            cov[i][j] = sum(p[i] * p[j] for p in points) / max(1, n)

    def power_vec(mat: List[List[float]], seed_vec: List[float]) -> Tuple[List[float], float]:
        v = list(seed_vec)
        for _ in range(40):
            nv = [sum(mat[r][c] * v[c] for c in range(d)) for r in range(d)]
            norm = math.sqrt(sum(x * x for x in nv)) or 1.0
            v = [x / norm for x in nv]
        lam = sum(v[r] * sum(mat[r][c] * v[c] for c in range(d)) for r in range(d))
        return v, lam

    v1, l1 = power_vec(cov, [1.0 / math.sqrt(d)] * d)
    cov2 = [[cov[r][c] - l1 * v1[r] * v1[c] for c in range(d)] for r in range(d)]
    v2, _ = power_vec(cov2, [(-1.0 if i % 2 else 1.0) / math.sqrt(d) for i in range(d)])

    coords: List[Tuple[float, float]] = []
    for p in points:
        x = sum(p[j] * v1[j] for j in range(d))
        y = sum(p[j] * v2[j] for j in range(d))
        coords.append((round(x, 4), round(y, 4)))
    return coords


def cluster_motion_descriptors(clips: Sequence[Dict[str, Any]], k: int = 4) -> Dict[str, Any]:
    """Run 0.90x kinematic QA + deterministic k-means clustering + 2D PCA projection."""
    if not clips:
        raise ValueError("clips list must not be empty")
    raw_mat = _extract_feature_matrix(clips)
    norm_mat = _zscore(raw_mat)
    labels = _kmeans_deterministic(norm_mat, k=k)
    coords = _pca_2d(norm_mat)

    items = []
    qa_pass_count = 0
    for clip, lab, (px, py) in zip(clips, labels, coords):
        qa = audit_motion_clip(clip)
        if qa["passed"]:
            qa_pass_count += 1
        items.append({
            "clip_id": qa["clip_id"],
            "archetype": clip.get("archetype", "unknown"),
            "robot_profile": qa["robot_profile"],
            "cluster_id": int(lab),
            "pca_x": px,
            "pca_y": py,
            "qa_passed": qa["passed"],
            "qa_errors": qa["errors"],
        })

    cluster_sizes: Dict[int, int] = {}
    for it in items:
        cluster_sizes[it["cluster_id"]] = cluster_sizes.get(it["cluster_id"], 0) + 1

    return {
        "schema": "guma_motion_cluster_report/1.0.0",
        "total_clips": len(items),
        "qa_passed_count": qa_pass_count,
        "qa_failed_count": len(items) - qa_pass_count,
        "k": k,
        "cluster_sizes": cluster_sizes,
        "items": items,
    }
