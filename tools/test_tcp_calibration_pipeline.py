"""Raw-CSV integration tests, including leakage and quality-failure cases."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from calibrate_tcp_tip import pipeline
from make_tcp_calibration_example import make_example
from tcp_calibration_io import parse_intervals, read_csv
from tcp_pivot_core import fit_mounts, rotation_from_named_axes
from evaluate_pico_tracker_nokov import load_tcp_reference


class TcpPipelineTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def run_pipeline(self, session, config, name="result"):
        out = self.root / name
        out.mkdir()
        return pipeline(session, config, session, out), out

    def test_two_hands_raw_csv_to_complete_matrices_and_independent_cad_comparison(self):
        session = self.root / "session"
        config, truth = make_example(session)
        result, output = self.run_pipeline(session, config)
        self.assertEqual(result["status"], "complete")
        for side in ("left", "right"):
            pair = result["pairs"][side]
            self.assertEqual(pair["measurement"], "full_pose")
            np.testing.assert_allclose(pair["T_tracker_tcp"]["matrix"], truth["pairs"][side]["F"], atol=1e-9)
            np.testing.assert_allclose(pair["T_Bs_Ts"]["matrix"], truth["pairs"][side]["X"], atol=1e-9)
            self.assertAlmostEqual(pair["cad_comparison"]["translation_distance_mm"], np.sqrt(56), places=7)
            self.assertAlmostEqual(pair["cad_comparison"]["rotation_difference_deg"], 2, places=7)
            self.assertLess(pair["pivot_check_mm"]["max"], 1e-7)
            self.assertEqual(pair["mount_check_position_mm"]["count"], 3)
        validation = read_csv(output / "validation.csv")
        pivot_checks = [r for r in validation if r["kind"] == "pivot" and r["role"] == "check"]
        self.assertTrue(all(float(r["pico_cad_tip_error_mm"]) > 7 for r in pivot_checks))
        self.assertTrue(all(float(r["pico_new_tip_error_mm"]) < 1e-7 for r in pivot_checks))
        self.assertTrue((output / "report.md").exists())
        self.assertTrue(result["synthetic_only"])

    def test_position_only_does_not_export_a_measured_quaternion_or_full_frame(self):
        session = self.root / "session"
        config, truth = make_example(session, False, ("left",))
        result, output = self.run_pipeline(session, config)
        pair = result["pairs"]["left"]
        self.assertEqual(pair["measurement"], "position_only")
        self.assertNotIn("T_tracker_tcp", pair)
        self.assertNotIn("T_body_tcp", pair)
        exported = json.loads((output / "candidate_overrides.json").read_text())
        self.assertNotIn("left_tracker_to_ee_quat", exported["robot_overrides"])
        np.testing.assert_allclose(pair["translation_m"], np.array(truth["pairs"]["left"]["F"])[:3, 3], atol=1e-9)

    def rewrite(self, path, rows):
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def test_changing_heldout_tip_data_cannot_change_fitted_tcp_or_mount(self):
        session = self.root / "session"
        config, _ = make_example(session, False, ("left",))
        original, _ = self.run_pipeline(session, config, "original")
        selected = [i for i in parse_intervals(session / "nokov/events.csv") if i.kind == "pivot" and i.role == "check"]
        def changed(t):
            return any(i.start_ns <= t <= i.end_ns for i in selected)
        path = session / "nokov/nokov_rigid_bodies.csv"
        rows = read_csv(path)
        changed_frames = set()
        for row in rows:
            if changed(int(row["receive_perf_ns"])):
                row["x_mm"] = str(float(row["x_mm"]) + 15)
                changed_frames.add(row["frame_no"])
        self.rewrite(path, rows)
        path = session / "nokov/nokov_rigid_body_markers.csv"
        rows = read_csv(path)
        for row in rows:
            if row["frame_no"] in changed_frames:
                row["x_mm"] = str(float(row["x_mm"]) + 15)
        self.rewrite(path, rows)
        config["validation_limits"] = {"pivot_check_max_mm": 2}
        mutated, _ = self.run_pipeline(session, config, "mutated")
        np.testing.assert_allclose(original["pairs"]["left"]["translation_m"], mutated["pairs"]["left"]["translation_m"], atol=1e-12)
        self.assertAlmostEqual(mutated["pairs"]["left"]["pivot_check_mm"]["max"], 15, places=7)
        self.assertEqual(mutated["status"], "needs_review")

    def test_bad_marker_frame_rejects_whole_label_and_is_auditable(self):
        session = self.root / "session"
        config, _ = make_example(session, False, ("left",))
        iv = next(i for i in parse_intervals(session / "nokov/events.csv") if i.kind == "pivot" and i.role == "fit")
        body = read_csv(session / "nokov/nokov_rigid_bodies.csv")
        frame = next(r["frame_no"] for r in body if int(r["receive_perf_ns"]) > iv.start_ns + 900_000_000)
        path = session / "nokov/nokov_rigid_body_markers.csv"
        rows = read_csv(path)
        next(r for r in rows if r["frame_no"] == frame)["x_mm"] = "9999"
        self.rewrite(path, rows)
        result, output = self.run_pipeline(session, config)
        self.assertEqual(result["status"], "needs_review")
        rejected = [r for r in read_csv(output / "intervals.csv") if r["status"] == "rejected"]
        self.assertEqual(len(rejected), 1)
        self.assertIn("marker", rejected[0]["reason"])
        self.assertEqual(result["pairs"]["left"]["pivot_diagnostics"]["pose_count"], 11)

    def test_missing_confidence_schema_fails_instead_of_assuming_healthy(self):
        session = self.root / "session"
        config, _ = make_example(session, False, ("left",))
        path = session / "pico/pico_tracker_poses.csv"
        rows = read_csv(path)
        for row in rows:
            del row["tracker_confidence"]
        self.rewrite(path, rows)
        with self.assertRaisesRegex(ValueError, "missing fields"):
            self.run_pipeline(session, config)

    def test_low_confidence_and_native_gap_cannot_survive_interval_selection(self):
        session = self.root / "session"
        config, _ = make_example(session, False, ("left",))
        ivs = [i for i in parse_intervals(session / "nokov/events.csv") if i.kind == "mount" and i.role == "check"]
        path = session / "pico/pico_tracker_poses.csv"
        rows = read_csv(path)
        for row in rows:
            if abs(int(row["host_receive_perf_ns"]) - (ivs[0].start_ns + 1_000_000_000)) < 10_000_000:
                row["tracker_confidence"] = "0"
        rows = [r for r in rows if not ivs[1].start_ns + 800_000_000 < int(r["host_receive_perf_ns"]) < ivs[1].start_ns + 1_000_000_000]
        self.rewrite(path, rows)
        result, output = self.run_pipeline(session, config)
        self.assertEqual(result["status"], "needs_review")
        rejected = [r for r in read_csv(output / "intervals.csv") if r["status"] == "rejected"]
        self.assertEqual(len(rejected), 2)
        self.assertTrue(any("confidence_guard" in r["reason"] for r in rejected))
        self.assertTrue(any("gap" in r["reason"] for r in rejected))

    def test_imported_mount_is_fixed_and_current_world_is_rebuilt(self):
        session = self.root / "session"
        config, truth = make_example(session, False, ("left",))
        original, out = self.run_pipeline(session, config, "original")
        config["mount_json"] = str(out / "result.json")
        config["mount_installation_confirmed"] = True
        config["synthetic_only"] = False
        imported, _ = self.run_pipeline(session, config, "imported")
        self.assertTrue(imported["synthetic_only"])
        np.testing.assert_allclose(imported["pairs"]["left"]["translation_m"], original["pairs"]["left"]["translation_m"], atol=1e-10)
        np.testing.assert_allclose(imported["T_nokov_pico_world"]["matrix"], truth["Y"], atol=1e-10)

    def test_missing_holdouts_report_needs_review_instead_of_passing(self):
        session = self.root / "session"
        config, _ = make_example(session, False, ("left",))
        path = session / "nokov/events.csv"
        self.rewrite(path, [r for r in read_csv(path) if "_check" not in r["note"]])
        result, _ = self.run_pipeline(session, config)
        self.assertEqual(result["status"], "needs_review")
        self.assertEqual(result["pairs"]["left"]["pivot_check_mm"], {"count": 0})

    def test_independent_reference_loader_keeps_z_and_prediction_separate(self):
        session = self.root / "session"
        config, expected = make_example(session, True, ("left",))
        result, out = self.run_pipeline(session, config)
        mount = {"pairs": result["pairs"]}
        truth, prediction = load_tcp_reference(out / "result.json", mount, self.root / "independent_session")
        np.testing.assert_allclose(truth["left"], expected["pairs"]["left"]["Z"], atol=1e-10)
        np.testing.assert_allclose(prediction["left"], expected["pairs"]["left"]["F"], atol=1e-10)
        with self.assertRaisesRegex(RuntimeError, "different session"):
            load_tcp_reference(out / "result.json", mount, session)
        mount["pairs"]["left"]["pico_tracker_serial"] = "wrong"
        with self.assertRaisesRegex(RuntimeError, "identity mismatch"):
            load_tcp_reference(out / "result.json", mount, self.root / "independent_session")

    def test_incomplete_or_overlapping_event_labels_fail(self):
        session = self.root / "session"
        make_example(session, False, ("left",))
        path = session / "nokov/events.csv"
        rows = read_csv(path)
        self.rewrite(path, rows[:-1])
        with self.assertRaisesRegex(ValueError, "unclosed"):
            parse_intervals(path)
        self.rewrite(path, [rows[0], rows[2], *rows[1:]])
        with self.assertRaisesRegex(ValueError, "overlapping"):
            parse_intervals(path)

    def test_mount_pure_translation_is_unobservable(self):
        n = np.repeat(np.eye(4)[None], 8, axis=0)
        n[:, 0, 3] = np.arange(8) * .1
        with self.assertRaisesRegex(ValueError, "rotations"):
            fit_mounts({"left": (n, n.copy())})

    def test_named_xz_axes_keep_right_handedness(self):
        r, _ = rotation_from_named_axes({"x": [1, 0, 0], "z": [0, 0, 1]})
        np.testing.assert_allclose(r, np.eye(3))

    def test_cli_runs_and_refuses_to_overwrite_previous_results(self):
        session = self.root / "session"
        make_example(session, False, ("left",))
        script = Path(__file__).with_name("calibrate_tcp_tip.py")
        command = [sys.executable, "-B", str(script), "--session-dir", str(session),
                   "--config", str(session / "tcp_config.json")]
        run = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
        rerun = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(rerun.returncode, 2)
        self.assertIn("already exists", rerun.stderr)


if __name__ == "__main__":
    unittest.main()
