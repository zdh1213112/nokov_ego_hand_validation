#!/usr/bin/env python3
"""Regression tests for marker-based NOKOV rigid-body pose cleaning."""
from __future__ import annotations

from argparse import Namespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from clean_nokov_rigid_body_poses import Frame, Pose, clean_body, fill_short_gaps
from render_pico_tracker_motion_magnitude_video import interpolate


TEMPLATE = {
    1: np.asarray([-20.0, -10.0, 0.0]),
    2: np.asarray([22.0, -8.0, 3.0]),
    3: np.asarray([-7.0, 25.0, 9.0]),
    4: np.asarray([8.0, 5.0, -18.0]),
}


def arguments() -> Namespace:
    return Namespace(
        minimum_marker_count=3,
        minimum_marker_gate_mm=1.0,
        marker_gate_mad_scale=8.0,
        candidate_residual_margin_mm=0.25,
        temporal_position_scale_mm=10.0,
        temporal_rotation_scale_deg=10.0,
    )


def make_frames() -> tuple[list[Frame], list[Pose]]:
    frames, truth = [], []
    origin = 1_000_000
    for index in range(120):
        position = np.asarray([0.5 * index, 3.0 * np.sin(index / 13), 0.0])
        rotation = Rotation.from_euler("xyz", [0.002 * index, 0.0, 0.004 * index])
        expected = Pose(position, rotation)
        truth.append(expected)
        raw = expected
        valid = "1"
        markers = [
            (marker_id, rotation.apply(point) + position)
            for marker_id, point in TEMPLATE.items()
        ]
        if index == 35:
            raw = Pose(position + [20.0, -8.0, 5.0], rotation * Rotation.from_euler("z", 95, degrees=True))
            # Reproduce a bad SDK marker association; exhaustive assignment must recover it.
            markers = [(1, markers[1][1]), (2, markers[0][1]), *markers[2:]]
        if index == 50:
            raw, valid, markers = None, "0", []
        if 80 <= index <= 90:
            raw, valid, markers = None, "0", []
        row = {
            "frame_no": str(index), "device_timestamp_raw": str(origin + 11 * index),
            "rigid_body_name": "test", "valid_numeric": valid,
        }
        frames.append(Frame(row, index, origin + 11 * index, raw, markers))
    return frames, truth


class CleaningTests(unittest.TestCase):
    def test_marker_resolve_short_fill_and_long_gap(self):
        frames, truth = make_frames()
        report = clean_body(frames, arguments())
        self.assertLess(report["raw_marker_residual"]["gate_mm"], 2.0)
        self.assertEqual(frames[35].status, "marker_resolved")
        self.assertLess(np.linalg.norm(frames[35].pose.position_mm - truth[35].position_mm), 1e-6)
        self.assertLess(
            np.degrees((frames[35].pose.rotation.inv() * truth[35].rotation).magnitude()), 1e-6
        )
        filled = fill_short_gaps(frames, 0.05)
        self.assertEqual(frames[50].status, "interpolated_short_gap")
        self.assertIsNotNone(frames[50].pose)
        self.assertTrue(all(frames[index].pose is None for index in range(80, 91)))
        self.assertEqual(len(filled), 1)

    def test_kabsch_solution_is_proper_rotation(self):
        frames, _truth = make_frames()
        clean_body(frames, arguments())
        matrix = frames[35].pose.rotation.as_matrix()
        self.assertAlmostEqual(float(np.linalg.det(matrix)), 1.0, places=9)
        self.assertTrue(np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9))

    def test_visualization_does_not_bridge_long_gap(self):
        data = {
            "time_from_baseline_s": np.asarray([0.0, 0.01, 0.20, 0.21]),
            "value": np.asarray([0.0, 1.0, 2.0, 3.0]),
        }
        result = interpolate(data, np.asarray([0.005, 0.10, 0.205]), 0.05)["value"]
        self.assertTrue(np.isfinite(result[[0, 2]]).all())
        self.assertTrue(np.isnan(result[1]))


if __name__ == "__main__":
    unittest.main()
