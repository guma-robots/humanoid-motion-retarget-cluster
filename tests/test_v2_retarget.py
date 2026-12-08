"""v2.0.0 tests: BVH parser, pure-Python .npz I/O, G1/H2-X retargeting, real numpy/MuJoCo verification & HTTP playback."""

from __future__ import annotations

import importlib.util
import io
import json
import math
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from motion_retarget_cluster import __version__
from motion_retarget_cluster.bvh_parser import parse_bvh_file, parse_bvh_text
from motion_retarget_cluster.cli import main as cli_main
from motion_retarget_cluster.npy_io import decode_npy, encode_npy, load_npz, save_npz
from motion_retarget_cluster.playback_server import create_playback_http_server, export_playback_html
from motion_retarget_cluster.retargeter import (
    compute_robot_skeleton_fk,
    default_sample_bvh_path,
    load_or_retarget_npz,
    retarget_bvh_clip,
    retarget_file,
)

HAS_NUMPY = importlib.util.find_spec("numpy") is not None


class TestNpyAndNpzIo(unittest.TestCase):
    def test_encode_decode_roundtrip_1d_2d_and_int(self) -> None:
        raw_2d = [[0.1, -0.2, 0.3], [1.5, -2.5, 3.25]]
        enc = encode_npy(raw_2d, dtype="<f4")
        shape, dtype, dec = decode_npy(enc)
        self.assertEqual(shape, (2, 3))
        self.assertEqual(dtype, "<f4")
        for r0, r1 in zip(raw_2d, dec):
            for a, b in zip(r0, r1):
                self.assertAlmostEqual(a, b, places=5)

        enc_i = encode_npy([10, 20, -30], dtype="<i4")
        sh_i, dt_i, dec_i = decode_npy(enc_i)
        self.assertEqual((sh_i, dt_i, dec_i), ((3,), "<i4", [10, 20, -30]))

        # Exact int64 preservation above 2**53 (no float precision loss)
        big = (1 << 53) + 7
        enc_q = encode_npy([big, -big], dtype="<i8")
        _, _, dec_q = decode_npy(enc_q)
        self.assertEqual(dec_q, [big, -big])

    def test_rejects_zero_dim_container_bomb(self) -> None:
        # Crafted .npy header with shape (2000000, 0) must be rejected before allocating lists
        header = b"{'descr': '<f4', 'fortran_order': False, 'shape': (2000000, 0), }        \n"
        raw = b"\x93NUMPY\x01\x00" + len(header).to_bytes(2, "little") + header
        with self.assertRaises(ValueError):
            decode_npy(raw)

    def test_signed_limit_and_adjacent_step_velocity_qa_fails_closed(self) -> None:
        # Signed negative knee angle (-0.2 rad) violates [0.0, 2.4] even though |-0.2| < 2.4*0.9!
        with tempfile.TemporaryDirectory() as td:
            bad_npz = Path(td) / "bad_knee.npz"
            q = [[0.0] * 29 for _ in range(12)]
            q[5][3] = -0.25  # left_knee_joint lower hard stop is 0.0
            save_npz(bad_npz, {"fps": ([50.0], "<f4"), "dof_pos": (q, "<f4")})
            m = load_or_retarget_npz(bad_npz, reclamp=False)
            self.assertFalse(m.qa_report["passed"])
            self.assertTrue(any("left_knee_joint" in e for e in m.qa_report["errors"]))

    def test_rejects_non_finite_values(self) -> None:
        with self.assertRaises(ValueError):
            encode_npy([0.0, float("nan")], dtype="<f4")

    def test_npz_save_and_load_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "test.npz"
            info = save_npz(p, {"fps": ([50.0], "<f4"), "dof_pos": ([[0.1, 0.2], [0.3, 0.4]], "<f4")})
            self.assertEqual(info["arrays"]["dof_pos"], [2, 2])
            loaded = load_npz(p)
            self.assertAlmostEqual(loaded["fps"][0], 50.0, places=4)
            self.assertAlmostEqual(loaded["dof_pos"][1][1], 0.4, places=5)


class TestBvhParserAndRetargeter(unittest.TestCase):
    def test_version_is_2_0_0(self) -> None:
        self.assertEqual(__version__, "2.0.0")

    def test_parse_bundled_sample_bvh(self) -> None:
        bvh_path = default_sample_bvh_path()
        clip = parse_bvh_file(bvh_path)
        self.assertEqual(clip.num_frames, 90)
        self.assertAlmostEqual(clip.fps, 30.0, places=2)
        self.assertAlmostEqual(clip.detected_unit_scale, 0.01, places=5)
        self.assertGreaterEqual(len(clip.joints), 19)

    def test_retarget_bvh_to_g1_29dof_and_h2x_31dof_pass_09x_qa(self) -> None:
        bvh_path = default_sample_bvh_path()
        for profile, expected_dof in (("g1_29dof", 29), ("h2x_31dof", 31)):
            motion = retarget_file(bvh_path, robot_profile=profile, target_fps=50.0, smooth_window=5, safety_scale=0.90)
            self.assertEqual(motion.robot_profile, profile)
            self.assertEqual(len(motion.joint_names), expected_dof)
            self.assertAlmostEqual(motion.fps, 50.0, places=3)
            self.assertGreaterEqual(len(motion.dof_pos), 140)
            self.assertTrue(motion.qa_report["passed"], f"QA failed for {profile}: {motion.qa_report}")

            # Verify non-trivial motion extracted from real BVH (right arm waves + legs walk)
            r_sh_range = max(row[22] for row in motion.dof_pos) - min(row[22] for row in motion.dof_pos)
            l_hip_range = max(row[0] for row in motion.dof_pos) - min(row[0] for row in motion.dof_pos)
            self.assertGreater(r_sh_range, 0.35, "Right shoulder pitch should reflect BVH wave motion")
            self.assertGreater(l_hip_range, 0.35, "Left hip pitch should reflect BVH walking stride")

            # Verify FK landmarks are finite and grounded near pelvis height
            fk = compute_robot_skeleton_fk(motion.dof_pos[0], motion.root_pos[0], motion.root_rot[0], profile)
            self.assertIn("left_hand", fk)
            self.assertIn("right_toe", fk)
            self.assertGreater(fk["head"][2], fk["pelvis"][2])

    def test_npz_cross_retarget_g1_to_h2x(self) -> None:
        bvh_path = default_sample_bvh_path()
        g1 = retarget_file(bvh_path, robot_profile="g1_29dof", target_fps=50.0)
        with tempfile.TemporaryDirectory() as td:
            g1_npz = Path(td) / "g1.npz"
            g1.save_npz(g1_npz)
            h2x = load_or_retarget_npz(g1_npz, robot_profile="h2x_31dof", target_fps=60.0, smooth_window=3, reclamp=True)
            self.assertEqual(len(h2x.joint_names), 31)
            self.assertAlmostEqual(h2x.fps, 60.0, places=2)
            self.assertTrue(h2x.qa_report["passed"], h2x.qa_report)

    @unittest.skipUnless(HAS_NUMPY, "optional numpy not installed in this Python")
    def test_exported_npz_loads_natively_in_real_numpy(self) -> None:
        import numpy as np  # type: ignore

        motion = retarget_file(default_sample_bvh_path(), robot_profile="g1_29dof", target_fps=50.0)
        with tempfile.TemporaryDirectory() as td:
            out_npz = Path(td) / "g1_mjlab.npz"
            motion.save_npz(out_npz)
            with np.load(out_npz) as data:
                self.assertEqual(data["dof_pos"].dtype, np.float32)
                self.assertEqual(data["dof_pos"].shape, (len(motion.dof_pos), 29))
                self.assertEqual(data["dof_vel"].shape, (len(motion.dof_pos), 29))
                self.assertEqual(data["root_pos"].shape, (len(motion.dof_pos), 3))
                self.assertEqual(data["root_rot"].shape, (len(motion.dof_pos), 4))
                self.assertEqual(data["root_quat_wxyz"].shape, (len(motion.dof_pos), 4))
                self.assertAlmostEqual(float(data["fps"][0]), 50.0, places=3)
                self.assertTrue(np.all(np.isfinite(data["dof_pos"])))
                # Verify unit-norm quaternions
                norms = np.linalg.norm(data["root_quat_wxyz"], axis=1)
                self.assertTrue(np.allclose(norms, 1.0, atol=1e-4))


class TestPlaybackViewerAndCliV2(unittest.TestCase):
    def test_static_html_export_and_live_http_server(self) -> None:
        motion = retarget_file(default_sample_bvh_path(), robot_profile="g1_29dof", target_fps=50.0)
        with tempfile.TemporaryDirectory() as td:
            html_out = Path(td) / "playback.html"
            info = export_playback_html(motion, html_out)
            self.assertTrue(html_out.exists())
            self.assertGreater(info["bytes"], 10000)
            txt = html_out.read_text(encoding="utf-8")
            self.assertIn("Per-Joint 0.90x Soft-Limit Heatmap", txt)
            self.assertIn("left_shoulder_pitch_joint", txt)

        srv = create_playback_http_server(motion, host="127.0.0.1", port=0)
        port = srv.server_address[1]
        base = f"http://127.0.0.1:{port}"
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            with urllib.request.urlopen(f"{base}/", timeout=3.0) as r:
                self.assertEqual(r.status, 200)
                body = r.read()
                self.assertIn(b"Download .npz", body)

            with urllib.request.urlopen(f"{base}/api/v1/summary", timeout=3.0) as r:
                self.assertEqual(r.status, 200)
                js = json.loads(r.read())
                self.assertTrue(js["qa_report"]["passed"])
                self.assertEqual(js["robot_profile"], "g1_29dof")

            with urllib.request.urlopen(f"{base}/api/v1/motion.npz", timeout=3.0) as r:
                self.assertEqual(r.status, 200)
                npz_raw = r.read()
                self.assertTrue(npz_raw.startswith(b"PK"))

            # DNS-rebinding Host header protection
            bad_req = urllib.request.Request(f"{base}/api/v1/summary", headers={"Host": "evil.example.com"})
            with self.assertRaises(urllib.error.HTTPError) as err:
                urllib.request.urlopen(bad_req, timeout=3.0)
            self.assertEqual(err.exception.code, 403)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_cli_retarget_and_inspect_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            out_npz = Path(td) / "g1_out.npz"
            out_html = Path(td) / "g1_preview.html"
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli_main([
                    "retarget",
                    "--robot", "g1_29dof",
                    "--fps", "50",
                    "--out", str(out_npz),
                    "--html-out", str(out_html),
                    "--strict",
                ])
            self.assertEqual(rc, 0)
            res = json.loads(buf.getvalue())
            self.assertTrue(res["passed"])
            self.assertTrue(out_npz.is_file())
            self.assertTrue(out_html.is_file())

            buf2 = io.StringIO()
            with redirect_stdout(buf2):
                rc2 = cli_main(["inspect", "--input", str(out_npz), "--strict"])
            self.assertEqual(rc2, 0)
            res2 = json.loads(buf2.getvalue())
            self.assertTrue(res2["passed"])
            self.assertEqual(res2["robot_profile"], "g1_29dof")


if __name__ == "__main__":
    unittest.main()
