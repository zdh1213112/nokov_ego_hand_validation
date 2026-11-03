"""Clock/mount direction and rejected-gap coverage for dense trajectory exports."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_pico_nokov_clean_trajectory import aligned_poses, disconnected, folds
from pico_tracker_validation_core import inverse_transform, pose_errors


class CleanTrajectoryTests(unittest.TestCase):
    def test_correct_time_world_and_mount_recover_same_physical_point(self):
        time = np.arange(0, 2, .01)
        poses = np.repeat(np.eye(4)[None], len(time), axis=0)
        poses[:, :3, :3] = Rotation.from_rotvec(time[:, None]*np.array([.1, .2, -.3])).as_matrix()
        poses[:, :3, 3] = time[:, None]*np.array([.2, -.1, .05])
        world = np.eye(4)
        world[:3, :3] = Rotation.from_rotvec([.3, -.2, .4]).as_matrix()
        world[:3, 3] = [.2, -.6, 1.1]
        mount = np.eye(4)
        mount[:3, :3] = Rotation.from_rotvec([-.1, .3, .05]).as_matrix()
        mount[:3, 3] = [.02, -.01, .03]
        pico_time = np.arange(.1, 1.7, .013)
        targets = 1.0001*pico_time+.04
        body, good, _ = aligned_poses(time, poses, np.ones(len(time), bool), targets)
        pico = inverse_transform(world) @ body @ mount
        position, angle = pose_errors(body @ mount, world @ pico)
        self.assertTrue(good.all())
        self.assertLess(position.max(), 1e-12)
        self.assertLess(angle.max(), 1e-12)
        # Wrong mount omission and wrong delay sign must produce measurable errors.
        wrong, _, _ = aligned_poses(time, poses, np.ones(len(time), bool), 1.0001*pico_time-.04)
        self.assertGreater(pose_errors(wrong @ mount, world @ pico)[0].mean(), .01)
        self.assertGreater(pose_errors(body, world @ pico)[0].mean(), .02)

    def test_bad_native_bracket_is_not_filled_and_large_gap_is_rejected(self):
        time = np.array([0., .01, .02, .03, .20, .21])
        poses = np.repeat(np.eye(4)[None], len(time), axis=0)
        good = np.array([True, False, True, True, True, True])
        values, keep, _ = aligned_poses(time, poses, good, np.array([.005, .015, .025, .1, .205]), guard_s=0)
        np.testing.assert_array_equal(keep, [False, False, True, False, True])
        self.assertTrue(np.isnan(values[~keep]).all())
        _, guarded, _ = aligned_poses(time, poses, good, np.array([.025]), guard_s=.02)
        self.assertFalse(guarded.any())

    def test_fold_boundaries_and_plot_gaps_stay_separate(self):
        np.testing.assert_array_equal(folds(np.array([0., .5, 7.5, 8., 8.5, 15.5, 16.5])),
                                      ['guard', 'train', 'guard', 'guard', 'heldout', 'guard', 'train'])
        time = np.array([0., .01, .02, .03, .2])
        t, v = disconnected(time, np.arange(5.), np.array([True, True, False, True, True]))
        self.assertEqual(t, [0., .01, None, .03, None, .2, None])
        self.assertEqual(v, [0., 1., None, 3., None, 4., None])


if __name__ == '__main__':
    unittest.main()
