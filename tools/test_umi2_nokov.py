"""Regression tests for the UMI2 camera-frame reference and scoring conventions."""
import unittest
from types import SimpleNamespace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from compare_umi2_nokov import check_interval, exported_track, match, statistics
from evaluate_umi2_nokov import fit_head, load_tracking, score, summarize
from umi2_head import fuse_head_rotations, gyro_check, stable_head, vector_clock
from umi2_reference import marker_registration, sample


class Umi2ValidationTests(unittest.TestCase):
    def test_head_fusion_preserves_motion_and_translation(self):
        t = np.arange(101)*20000
        ns = np.arange(1001)*2000000
        # Gyro x maps to head y. An arbitrary initial world orientation must cancel.
        basis = np.eye(4)
        basis[:3, :3] = Rotation.from_euler("z", 90., degrees=True).as_matrix()
        imu = (ns, np.tile([2., 0., 0.], (len(ns), 1)),
               dict(timeshift_cam_imu=0., T_cam_imu=basis))
        path = np.tile(np.eye(4), (len(t), 1, 1))
        path[:, :3, :3] = (Rotation.from_euler("x", .7) *
                            Rotation.from_euler("y", t*2.e-6)).as_matrix()
        path[:, 0, 3] = np.arange(len(t))*.02
        exact, _ = fuse_head_rotations(path, t, imu, np.eye(4))
        np.testing.assert_allclose(exact, path, atol=1.e-10)
        optical = path.copy()
        optical[50, :3, :3] = path[50, :3, :3] @ Rotation.from_euler("x", .04).as_matrix()
        fused, audit = fuse_head_rotations(optical, t, imu, np.eye(4))
        self.assertEqual(audit["fused"], len(path))
        np.testing.assert_array_equal(fused[:, :3, 3], path[:, :3, 3])
        self.assertLess(np.linalg.norm(fused[50]-path[50]), .01)
        self.assertGreater(np.linalg.norm(optical[50]-path[50]), .04)

    def test_head_fusion_splits_at_sensor_gaps(self):
        t = np.arange(21)*20000
        ns = np.arange(201)*2000000
        ns = ns[(ns <= 160000000) | (ns >= 240000000)]
        imu = (ns, np.zeros((len(ns), 3)), dict(timeshift_cam_imu=0., T_cam_imu=np.eye(4)))
        path = np.tile(np.eye(4), (len(t), 1, 1))
        path[10:, :3, :3] = Rotation.from_euler("x", .5).as_matrix()
        path[16] = np.nan
        path[17:, :3, :3] = Rotation.from_euler("x", .9).as_matrix()
        fused, audit = fuse_head_rotations(path, t, imu, np.eye(4))
        np.testing.assert_allclose(fused, path, atol=1.e-12)
        self.assertEqual(audit["missing"], 1)
        self.assertGreaterEqual(audit["optical_fallback"], 3)
        with self.assertRaisesRegex(ValueError, "coverage"):
            fuse_head_rotations(path, t+10000000, imu, np.eye(4))

    def test_comparison_uses_shared_reference_and_sdk_speed(self):
        stamps = np.arange(3)*10000
        poses = np.tile(np.eye(4), (3, 1, 1))
        sdk = score("left", stamps, stamps, ["measured"]*3, poses, poses)
        sdk[0]["speed_m_s"] = .6
        stable = [dict(row, speed_m_s=.1, position_mm=2.) for row in sdk]
        stable[1].update(reference_valid=False, position_mm=None, rotation_deg=None)
        result = statistics(match({"sdk": sdk, "stable": stable}))
        for mode in result.values():
            self.assertEqual(mode["all"]["count"], 2)
            self.assertEqual(mode["fast"]["count"], 1)
            self.assertEqual(mode["invalid_reference"], 1)
            self.assertEqual(mode["within_3mm"], 2)
        self.assertTrue(sdk[1]["reference_valid"])
        stable[2]["timestamp_us"] += 1
        with self.assertRaisesRegex(ValueError, "Mismatched"):
            match({"sdk": sdk, "stable": stable})

    def test_comparison_rejects_overlap(self):
        intervals = []
        check_interval(intervals, 100, 200)
        check_interval(intervals, 201, 300)
        for start, stop in [(0, 100), (201, 300), (150, 250)]:
            with self.assertRaises(ValueError):
                check_interval(intervals, start, stop)

    def test_archived_poses_ignore_prior_error_and_speed(self):
        stamps = np.array([1, 2])
        original = (stamps, stamps, None, None, 2)
        rows = {("left", 1): dict(status="measured", tx_m=".1", ty_m="0", tz_m="0",
                                  qx="0", qy="0", qz="0", qw="1", after_mm="ignored", speed_m_s="ignored"),
                ("left", 2): dict(status="lost")}
        _, _, status, poses, tag = exported_track("left", original, rows)
        self.assertEqual(tag, 2)
        self.assertEqual(status.tolist(), ["measured", "lost"])
        self.assertAlmostEqual(poses[0, 0, 3], .1)
        self.assertTrue(np.isnan(poses[1]).all())
        with self.assertRaises(ValueError):
            exported_track("right", original, rows)

    def test_gyro_comparison_skips_missing_frames_and_empty_switches(self):
        imu = (np.arange(41)*1000000, np.zeros((41, 3)), {"T_cam_imu": np.eye(4)})
        sdk = (np.arange(5)*10, np.arange(5), np.zeros((5, 3)), np.tile([0., 0., 0., 1.], (5, 1)))
        stable = tuple(x[[0, 1, 3, 4]] for x in sdk)
        rows = [SimpleNamespace(markers=[1, 2, 3])]*5
        result = gyro_check(imu, sdk, stable, rows, np.eye(4), np.eye(4), 0.)
        self.assertEqual(result["adjacent"], 2)
        self.assertEqual(result["switches"], 0)
        self.assertIsNone(result["stable"]["switch_mean_deg"])
        self.assertAlmostEqual(result["sdk"]["all_p95_deg"], 0.)

    def test_stable_head_is_insensitive_to_intermittent_marker(self):
        local = np.array([[0., 0., 0.], [50., 0., 0.], [0., 30., 0.], [0., 0., 25.]])
        transform = Rotation.from_euler("y", 20, degrees=True)
        observed = transform.apply(local) + [100., 200., 300.]
        observed[-1] += 1.  # Intermittent marker must not move the estimated pose.
        rows = [SimpleNamespace(timestamp=i*10, frame_no=i, markers=list(enumerate(observed[:n])))
                for i, n in enumerate([4, 3, 4])]
        head, audit = stable_head(rows, dict(enumerate(local)))
        self.assertEqual(audit["marker_ids"], [0, 1, 2])
        np.testing.assert_allclose(head[2], [[100., 200., 300.]]*3, atol=1e-9)
        np.testing.assert_allclose(Rotation.from_quat(head[3]).as_matrix(),
                                   [transform.as_matrix()]*3, atol=1e-9)
        rows[0].markers.pop(1)
        with self.assertRaises(ValueError):
            stable_head(rows, dict(enumerate(local)))

    def test_stable_head_rejects_nearly_collinear_markers(self):
        local = np.array([[0., 0., 0.], [50., 0., 0.], [100., 1., 0.]])
        row = SimpleNamespace(markers=list(enumerate(local)))
        with self.assertRaisesRegex(ValueError, "transverse spread"):
            stable_head([row, row], dict(enumerate(local)))

    def test_vector_clock_requires_consensus(self):
        ns = np.arange(8001, dtype=np.int64)*1000000
        t = ns*1.e-9
        gyro = np.column_stack([.2*np.cos(6*t), .13*np.sin(13*t), .1*np.cos(8*t)])
        motion = Rotation.from_rotvec(.0005*(gyro[:-1]+gyro[1:])).as_matrix()
        rotations = np.empty((len(ns), 3, 3))
        rotations[0] = np.eye(3)
        for i, step in enumerate(motion):
            rotations[i+1] = rotations[i] @ step
        head = (np.arange(0, 8001, 10)+6, np.arange(801), None,
                Rotation.from_matrix(rotations[::10]).as_quat())
        result = vector_clock(ns, gyro, head, 0.)
        self.assertAlmostEqual(result["applied_ms"], 6., delta=.3)
        self.assertEqual(vector_clock(ns, np.zeros_like(gyro), head, 0.)["applied_ms"], 0.)
        self.assertEqual(vector_clock(ns[::20], gyro[::20], head, 0.)["applied_ms"], 0.)
        head[0][400:] -= 4
        self.assertEqual(vector_clock(ns, gyro, head, 0.)["applied_ms"], 0.)
        self.assertEqual(vector_clock(ns, gyro, head, 6.)["applied_ms"], 0.)

    def test_joint_calibration_recovers_camera_to_head(self):
        rng = np.random.default_rng(721)
        transforms = np.tile(np.eye(4), (83, 1, 1))
        transforms[:, :3, :3] = Rotation.random(83, random_state=rng).as_matrix()
        transforms[:, :3, 3] = rng.normal(0, .12, (83, 3))
        head, left, right = transforms[:3]
        chunks = []
        for mount, visual in zip((left, right), np.split(transforms[3:], 2)):
            body = head @ visual @ np.linalg.inv(mount)
            chunks.append((body, visual))
        recovered, _ = fit_head(chunks)
        np.testing.assert_allclose(recovered, head, atol=1e-7)

    def test_sdk_marker_registration_uses_metres(self):
        points = np.array([[0, 0, 0], [50, 0, 0], [0, 30, 0], [0, 0, 25]])
        rotation = Rotation.from_euler("z", 30, degrees=True)
        observed = rotation.apply(points)+[20, -10, 5]
        result, _ = marker_registration(dict(enumerate(points)), dict(enumerate(observed)))
        np.testing.assert_allclose(result[:3, :3], rotation.as_matrix(), atol=1e-10)
        np.testing.assert_allclose(result[:3, 3], [.02, -.01, .005])
        observed[0] += 20
        with self.assertRaises(ValueError):
            marker_registration(dict(enumerate(points)), dict(enumerate(observed)))

    def test_no_interpolation_across_missing_sdk_frame(self):
        body = (np.array([1000, 1010, 1020]), np.array([7, 8, 10]),
                np.array([[0, 0, 0], [100, 0, 0], [200, 0, 0]]),
                np.tile([0., 0., 0., 1.], (3, 1)))
        clock = dict(cam_to_imu_ms=2., head_clock=dict(full=dict(offset_ms=3.)))
        pose = sample({"head": body}, np.array([1000000, 1010000]), clock)["head"]
        self.assertAlmostEqual(pose[0, 0, 3], .05)
        self.assertTrue(np.isnan(pose[1]).all())
        clock["vector_check"] = dict(applied_ms=-2.)
        shifted = sample({"head": body}, np.array([1000000, 1010000]), clock)["head"]
        self.assertAlmostEqual(shifted[0, 0, 3], .03)
        self.assertTrue(np.isnan(shifted[1]).all())

    def test_lost_invalid_and_interpolated_are_distinct(self):
        stamps = np.arange(5)*10000
        truth = np.tile(np.eye(4), (5, 1, 1))
        truth[:, 0, 3] = stamps*1e-6
        observations = truth.copy()
        observations[:, 1, 3] = .003
        observations[1, :3, :3] = Rotation.from_euler("x", 2., degrees=True).as_matrix()
        truth[-1] = np.nan
        rows = score("left", stamps, stamps, ["measured", "interpolated", "lost", "flow_only", "measured"],
                     observations, truth)
        result = summarize(rows)
        self.assertEqual((result["lost"], result["invalid_reference"]), (1, 1))
        self.assertEqual(result["all"]["count"], 3)
        self.assertEqual(result["visual"]["count"], 2)
        self.assertEqual(result["fast"]["count"], 2)
        self.assertAlmostEqual(result["all"]["position_mm"]["mean"], 3.)
        self.assertAlmostEqual(result["interpolated"]["rotation_deg"]["mean"], 2.)

    def test_no_double_exposure_shift(self):
        with TemporaryDirectory() as folder:
            base = Path(folder)
            (base/"left").mkdir()
            t = np.array([100000, 133333])
            np.savez(base/"left/global_poses.npz", timestamp_us=t, exposure_timestamp_us=t-9982,
                     status=["measured", "measured"], T_cam0_global_filtered=np.tile(np.eye(4), (2, 1, 1)),
                     reference_tag_id=2)
            np.testing.assert_array_equal(load_tracking(base, "left", -9982, "filtered")[1], t-9982)
            with self.assertRaises(ValueError):
                load_tracking(base, "left", 0, "filtered")


if __name__ == "__main__":
    unittest.main()
