"""Synthetic checks for the head rigid-body to headset calibration convention."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_pico_head_mount_cross_session import AlignedHead, evaluate, solve_mount
from evaluate_pico_head_native_increments import compare
from pico_tracker_validation_core import inverse_transform


class HeadMountCrossSessionTests(unittest.TestCase):
    @staticmethod
    def synthetic_poses() -> tuple[AlignedHead, np.ndarray]:
        time = np.arange(0.0, 18.0, 0.02)
        pico = np.broadcast_to(np.eye(4), (len(time), 4, 4)).copy()
        angles = np.column_stack((
            0.28 * np.sin(0.8 * time),
            0.24 * np.sin(1.1 * time + 0.4),
            0.32 * np.sin(0.65 * time + 0.7),
        ))
        pico[:, :3, :3] = Rotation.from_rotvec(angles).as_matrix()
        pico[:, :3, 3] = np.column_stack((
            0.15 * np.sin(0.3 * time),
            0.11 * np.sin(0.4 * time + 0.2),
            0.07 * np.cos(0.55 * time),
        ))
        mount = np.eye(4)
        mount[:3, :3] = Rotation.from_euler("xyz", [12, -18, 30], degrees=True).as_matrix()
        mount[:3, 3] = [0.035, -0.021, 0.062]
        world = np.eye(4)
        world[:3, :3] = Rotation.from_euler("xyz", [-27, 16, 42], degrees=True).as_matrix()
        world[:3, 3] = [0.8, -0.5, 1.1]
        nokov = world @ pico @ inverse_transform(mount)
        return AlignedHead(time, pico, nokov, np.zeros(len(time))), mount

    def test_recovers_mount_and_zeroes_held_out_relative_motion(self) -> None:
        aligned, expected = self.synthetic_poses()
        fitted, diagnostics = solve_mount(aligned, 0.0, 12.0, 25, 3.0)
        self.assertEqual(diagnostics["translation_linear_rank"], 3)
        self.assertGreater(diagnostics["pair_count"], 20)
        np.testing.assert_allclose(fitted[:3, 3], expected[:3, 3], atol=1e-10)
        self.assertLess(
            Rotation.from_matrix(fitted[:3, :3].T @ expected[:3, :3]).magnitude(),
            1e-10,
        )
        held_out = AlignedHead(
            aligned.time_s[600:] - aligned.time_s[600],
            aligned.pico_head[600:], aligned.nokov_rigid[600:],
            aligned.max_bracket_gap_s[600:],
        )
        summary, frames = evaluate(held_out, fitted, 0.5)
        self.assertEqual(summary["aligned_frame_count"], len(frames))
        self.assertLess(summary["relative_translation_error_mm"]["max"], 1e-6)
        self.assertLess(summary["relative_rotation_error_deg"]["max"], 1e-6)
        self.assertLess(summary["endpoint"]["absolute_magnitude_difference_mm"], 1e-6)

    def test_native_magnitudes_preserve_rotation_angle_but_include_lever_arm(self) -> None:
        aligned, mount = self.synthetic_poses()
        result, _ = compare(aligned, 0.5)
        self.assertLess(result["rotation_angle_magnitude_error_deg"]["max"], 1e-6)
        self.assertGreater(result["translation_magnitude_error_mm"]["median"], 0.1)

        # With rotation held fixed, the two rigidly attached origins have the
        # same translation length even though their absolute coordinates differ.
        world = aligned.nokov_rigid[0] @ mount @ inverse_transform(aligned.pico_head[0])
        pico = aligned.pico_head.copy()
        pico[:, :3, :3] = pico[0, :3, :3]
        nokov = world @ pico @ inverse_transform(mount)
        pure_translation = AlignedHead(aligned.time_s, pico, nokov, aligned.max_bracket_gap_s)
        result, _ = compare(pure_translation, 0.5)
        self.assertLess(result["translation_magnitude_error_mm"]["max"], 1e-6)


if __name__ == "__main__":
    unittest.main()
