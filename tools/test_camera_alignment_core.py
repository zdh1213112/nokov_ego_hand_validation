#!/usr/bin/env python3
"""Regression tests for NOKOV/WiLoR camera-overlay geometry."""

from __future__ import annotations

import unittest

import numpy as np

import diagnose_nokov_coordinate_chain as coordinate_diagnostic
import analyze_wilor_nokov_motion as motion_analysis
import analyze_wilor_nokov_sequence_metrics as sequence_metrics
import calibrate_nokov_camera_multiframe as multiframe_calibration
import evaluate_wilor_against_nokov as wilor_evaluation
import render_nokov_wilor_camera_alignment as overlay
import refine_nokov_marker_camera_alignment as marker_refinement


class CameraAlignmentCoreTest(unittest.TestCase):
    def test_hand_centroid_translation_is_reported_in_millimetres(self) -> None:
        reference = np.zeros((21, 3), dtype=np.float64)
        reference[:, 0] = np.linspace(0.0, 0.20, 21)
        prediction = reference + np.asarray([0.010, -0.020, 0.030])
        result = motion_analysis._hand_centroid_translation(
            reference, np.ones(21, dtype=bool), prediction, 12
        )
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result["delta_mm"], [10.0, -20.0, 30.0])
        self.assertAlmostEqual(result["error_mm"], np.sqrt(1400.0))

    def test_self_referenced_motion_removes_a_constant_system_offset(self) -> None:
        reference = np.zeros((2, 2, 21, 3), dtype=np.float64)
        reference[1, :, :, 0] = 0.050
        prediction = reference + np.asarray([0.010, -0.020, 0.030])
        valid = np.ones((2, 2, 21), dtype=bool)
        center_rows, tip_rows = motion_analysis._self_referenced_motion(
            reference, valid, prediction,
            np.asarray([100, 200], dtype=np.int64), [0, 1], 12,
        )
        self.assertTrue(center_rows)
        self.assertTrue(tip_rows)
        np.testing.assert_allclose(
            [row["translation_motion_error_mm"] for row in center_rows], 0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            [row["fingertip_motion_error_mm"] for row in tip_rows], 0.0,
            atol=1e-12,
        )

    def test_full_sequence_ate_and_rpe_remove_constant_offset_without_t0(self) -> None:
        samples = [
            {
                "sync_index": index,
                "timestamp_ns": index,
                "side": "left",
                "gt": np.asarray([0.1 * index, 0.0, 0.0]),
                "prediction": np.asarray([0.1 * index + 0.025, -0.010, 0.005]),
            }
            for index in range(4)
        ]
        bias = sequence_metrics._robust_bias(samples, "gt", "prediction")
        np.testing.assert_allclose(bias, [0.025, -0.010, 0.005])
        ate = sequence_metrics._ate_rows(samples, "gt", "prediction", bias)
        rpe = sequence_metrics._rpe_rows(samples, "gt", "prediction", (1,))
        np.testing.assert_allclose([row["ate_mm"] for row in ate], 0.0, atol=1e-12)
        np.testing.assert_allclose([row["rpe_mm"] for row in rpe], 0.0, atol=1e-12)

    def test_double_sphere_optical_axis_projects_to_principal_point(self) -> None:
        camera = {
            "image_size": [640, 480],
            "distortion": [500.0, 505.0, 321.0, 239.0, -0.003, 0.57],
        }
        pixels, valid = overlay.project_double_sphere(
            camera, np.asarray([[0.0, 0.0, 1.0]])
        )
        self.assertTrue(valid[0])
        np.testing.assert_allclose(pixels[0], [321.0, 239.0], atol=1e-12)

    def test_marker_interpolation_rejects_a_large_gap(self) -> None:
        times = np.asarray([0.0, 0.01, 0.20, 0.21])
        points = np.zeros((4, 2, 24, 3), dtype=np.float64)
        points[:, :, :, 0] = times[:, None, None] * 100.0
        valid = np.ones((4, 2, 24), dtype=bool)
        result, result_valid, _ = overlay.interpolate_markers(
            times, points, valid, np.asarray([0.005, 0.10, 0.205]), 0.05
        )
        self.assertTrue(np.all(result_valid[0]))
        self.assertFalse(np.any(result_valid[1]))
        self.assertTrue(np.all(result_valid[2]))
        self.assertAlmostEqual(result[0, 0, 0, 0], 0.5)

    def test_centroid_cost_is_independent_of_hand_order(self) -> None:
        first = {
            0: np.asarray([[10.0, 20.0], [12.0, 20.0]]),
            1: np.asarray([[100.0, 30.0], [102.0, 30.0]]),
        }
        swapped = {
            0: np.asarray([[100.0, 30.0], [102.0, 30.0]]),
            1: np.asarray([[10.0, 20.0], [12.0, 20.0]]),
        }
        self.assertAlmostEqual(overlay.coarse_centroid_cost(first, swapped), 0.0)

    def test_skeleton_interpolation_preserves_all_segment_visibility(self) -> None:
        times = np.asarray([0.0, 0.01])
        points = np.zeros((2, 2, 26, 3), dtype=np.float64)
        points[1, :, :, 0] = 10.0
        valid = np.ones((2, 2, 26), dtype=bool)
        result, result_valid, _ = marker_refinement.interpolate_skeleton(
            times, points, valid, np.asarray([0.005]), 0.05
        )
        self.assertTrue(np.all(result_valid))
        np.testing.assert_allclose(result[0, :, :, 0], 5.0)

    def test_preview_selection_accepts_one_hand_in_target_camera(self) -> None:
        rows = [{"sync_index": "7"}]
        accepted = {
            7: {
                "hands": [{
                    "side": 1,
                    "views": {"camera2": {"joints_2d": np.zeros((21, 2)).tolist()}},
                }]
            }
        }
        selected = coordinate_diagnostic.choose_preview_indices(
            rows, accepted, {0: 12.0}, "camera2", 8
        )
        self.assertEqual(selected, [0])

    def test_multiframe_shift_vote_recovers_one_to_one_matches(self) -> None:
        predicted = np.asarray([[10.0, 20.0], [30.0, 25.0], [55.0, 60.0]])
        components = np.vstack([predicted + [18.0, -7.0], [[200.0, 100.0]]])
        rows, columns, distances, shift = (
            multiframe_calibration.associate_with_shift_vote(
                predicted, components, gate_px=3.0, max_shift_px=30.0
            )
        )
        self.assertEqual(len(rows), 3)
        np.testing.assert_allclose(components[columns], predicted[rows] + shift, atol=1e-12)
        np.testing.assert_allclose(shift, [18.0, -7.0], atol=1e-12)
        np.testing.assert_allclose(distances, 0.0, atol=1e-12)

    def test_canonical_ego_to_raw_imu_axis_mapping(self) -> None:
        transform = multiframe_calibration.canonical_ego_to_raw_imu()
        np.testing.assert_allclose(transform[:3, 3], 0.0)
        np.testing.assert_allclose(
            transform[:3, :3] @ [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]
        )
        np.testing.assert_allclose(
            transform[:3, :3] @ [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]
        )

    def test_prediction_hypotheses_are_assigned_by_physical_image_location(self) -> None:
        reference = np.zeros((2, 21, 2), dtype=np.float64)
        reference[0, :, 0] = 100.0
        reference[1, :, 0] = 500.0
        valid = np.ones((2, 21), dtype=bool)
        left = reference[0] + [2.0, -1.0]
        right = reference[1] + [-2.0, 1.0]
        row = {
            "hands": [
                {"detection_index": 4, "is_right": 0, "joints_2d": left.tolist()},
                {"detection_index": 4, "is_right": 1, "joints_2d": left.tolist()},
                {"detection_index": 9, "is_right": 0, "joints_2d": right.tolist()},
                {"detection_index": 9, "is_right": 1, "joints_2d": right.tolist()},
            ]
        }
        selected = wilor_evaluation._select_prediction_hands(row, reference, valid)
        self.assertEqual(set(selected), {0, 1})
        np.testing.assert_allclose(selected[0], left)
        np.testing.assert_allclose(selected[1], right)

    def test_nokov_marker_proxy_uses_palm_root_and_named_finger_chains(self) -> None:
        self.assertEqual(wilor_evaluation.LEFT_MARKER_INDEX_BY_JOINT.tolist(), [
            0,
            4, 8, 6, 7,
            9, 10, 11, 5,
            12, 13, 14, 15,
            16, 17, 18, 19,
            20, 21, 22, 23,
        ])
        self.assertEqual(wilor_evaluation.RIGHT_MARKER_INDEX_BY_JOINT.tolist(), [
            0,
            4, 5, 6, 7,
            8, 9, 10, 11,
            12, 13, 14, 15,
            16, 17, 18, 19,
            20, 21, 22, 23,
        ])
        self.assertEqual(wilor_evaluation.MARKER_NAME_BY_JOINT[0], "HandOffset")
        self.assertEqual(
            wilor_evaluation.MARKER_NAME_BY_JOINT[1:5],
            ("FingerThumb1", "FingerThumb2", "FingerThumb3", "FingerThumb4"),
        )
        self.assertEqual(
            wilor_evaluation.MARKER_NAME_BY_JOINT[5:9],
            ("FingerIndex1", "FingerIndex2", "FingerIndex3", "FingerIndex4"),
        )

    def test_fusion_selection_masks_unsupported_and_impossible_depth(self) -> None:
        points = np.zeros((21, 3), dtype=np.float64)
        points[:, 2] = 0.5
        points[4, 0] = 0.6
        support = np.full(21, 3, dtype=np.int64)
        support[8] = 0
        selected = wilor_evaluation._select_fusion_hands(
            {"hands": [{
                "side": 0,
                "joints_base_m": points.tolist(),
                "inlier_view_counts": support.tolist(),
            }]},
            {}, np.empty((2, 21, 2)), np.zeros((2, 21), dtype=bool),
            "reported", 0.35,
        )
        self.assertTrue(np.isnan(selected[0][4]).all())
        self.assertTrue(np.isnan(selected[0][8]).all())
        self.assertTrue(np.isfinite(selected[0][3]).all())


if __name__ == "__main__":
    unittest.main()
