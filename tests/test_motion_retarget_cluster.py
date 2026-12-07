import copy
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from motion_retarget_cluster.cli import main as cli_main
from motion_retarget_cluster.clustering import cluster_motion_descriptors
from motion_retarget_cluster.kinematic_qa import audit_motion_clip
from motion_retarget_cluster.visualizer import export_cluster_html

SAMPLE_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_motion_descriptors.json"


class TestMotionRetargetCluster(unittest.TestCase):
    def setUp(self):
        self.clips = json.loads(SAMPLE_PATH.read_text(encoding="utf-8"))

    def test_01_all_24_synthetic_clips_pass_09x_qa(self):
        self.assertEqual(len(self.clips), 24)
        for c in self.clips:
            rep = audit_motion_clip(c)
            self.assertTrue(rep["passed"], rep)

    def test_02_09x_soft_limit_breach_fails_closed(self):
        bad = copy.deepcopy(self.clips[0])
        bad["max_abs_joint_pos_rad"][5] = 1.85
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("0.90x soft limit" in e for e in rep["errors"]))

    def test_03_velocity_spike_fails_closed(self):
        bad = copy.deepcopy(self.clips[0])
        bad["max_abs_joint_vel_rad_s"] = 18.5
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("velocity" in e.lower() for e in rep["errors"]))

    def test_04_root_tilt_instability_fails_closed(self):
        bad = copy.deepcopy(self.clips[0])
        bad["worst_root_grav_z"] = -0.20
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("stability threshold" in e for e in rep["errors"]))

    def test_05_h2x_31dof_profile_supported(self):
        c = copy.deepcopy(self.clips[0])
        c["robot_profile"] = "h2x_31dof"
        c["max_abs_joint_pos_rad"] = [0.5] * 31
        c["joint_abs_limits_rad"] = [2.0] * 31
        self.assertTrue(audit_motion_clip(c)["passed"])

    def test_06_wrong_dof_length_rejected(self):
        bad = copy.deepcopy(self.clips[0])
        bad["max_abs_joint_pos_rad"] = [0.5] * 12
        self.assertFalse(audit_motion_clip(bad)["passed"])

    def test_07_clustering_is_deterministic_and_separates_4_clusters(self):
        r1 = cluster_motion_descriptors(self.clips, k=4)
        r2 = cluster_motion_descriptors(self.clips, k=4)
        self.assertEqual(r1["items"], r2["items"])
        self.assertEqual(r1["qa_passed_count"], 24)
        self.assertEqual(len(r1["cluster_sizes"]), 4)

    def test_08_clustering_flags_failed_clip_in_report(self):
        mod = copy.deepcopy(self.clips)
        mod[0]["max_abs_joint_pos_rad"][0] = 1.99
        rep = cluster_motion_descriptors(mod, k=4)
        self.assertEqual(rep["qa_failed_count"], 1)
        self.assertFalse(rep["items"][0]["qa_passed"])

    def test_09_html_cluster_visualizer_generates_clean_file(self):
        rep = cluster_motion_descriptors(self.clips, k=4)
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "clusters.html"
            res = export_cluster_html(rep, out)
            self.assertTrue(out.exists())
            self.assertGreater(res["bytes"], 1500)
            self.assertIn("syn_locomotion_walk_01", out.read_text(encoding="utf-8"))

    def test_10_cli_end_to_end_strict_passes_clean(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "viz.html"
            rc = cli_main(["--input", str(SAMPLE_PATH), "--k", "4", "--html-out", str(out), "--strict"])
            self.assertEqual(rc, 0)
            self.assertTrue(out.exists())

    # --- Regression tests from independent security audit ---
    def test_11_non_finite_fps_rejected(self):
        bad = copy.deepcopy(self.clips[0])
        bad["fps"] = math.nan
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("fps" in e for e in rep["errors"]))

    def test_12_out_of_range_normalized_gravity_rejected(self):
        bad = copy.deepcopy(self.clips[0])
        bad["worst_root_grav_z"] = -2.5
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("unit range" in e for e in rep["errors"]))

    def test_13_non_finite_feature_rejected_in_clustering(self):
        bad = copy.deepcopy(self.clips)
        bad[0]["features"]["cadence_hz"] = math.nan
        with self.assertRaises(ValueError):
            cluster_motion_descriptors(bad, k=4)

    def test_14_cli_strict_exits_nonzero_on_qa_failure(self):
        bad = copy.deepcopy(self.clips)
        bad[0]["max_abs_joint_pos_rad"][0] = 1.99
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "bad_clips.json"
            fp.write_text(json.dumps(bad), encoding="utf-8")
            self.assertEqual(cli_main(["--input", str(fp), "--k", "4"]), 0)
            self.assertEqual(cli_main(["--input", str(fp), "--k", "4", "--strict"]), 1)

    def test_15_boolean_fps_and_num_frames_rejected(self):
        bad = copy.deepcopy(self.clips[0])
        bad["fps"] = True
        bad["num_frames"] = True
        rep = audit_motion_clip(bad)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 2)

    def test_16_cli_malformed_feature_returns_structured_json_exit_1(self):
        import contextlib
        import io

        bad = copy.deepcopy(self.clips)
        bad[0]["features"]["cadence_hz"] = float("inf")
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "inf_feature.json"
            fp.write_text(json.dumps(bad), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main(["--input", str(fp), "--k", "4", "--strict"])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertFalse(payload["passed"])
            self.assertIn("cadence_hz", payload["error"])


if __name__ == "__main__":
    unittest.main()
