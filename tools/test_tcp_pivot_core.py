import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from tcp_pivot_core import (
    calibrate, compare_with_cad, pivot_calibrate, rotation_from_xy,
    stable_pose, tcp_from_body, translation_axis_in_body,
)


def transform(r, p):
    a = np.eye(4)
    a[:3, :3] = r
    a[:3, 3] = p
    return a


def synthetic_contacts(count=40):
    rng = np.random.default_rng(17)
    r = Rotation.from_euler('xyz', rng.uniform(-1, 1, (count, 3))).as_matrix()
    u = np.array([.12, -.03, .08])
    c = np.array([.4, .2, .7])
    a = np.stack([transform(ri, c - ri @ u) for ri in r])
    return a, u, c


def guided_run(r_world_body, axis_body):
    return np.stack([transform(r_world_body, np.array([.4, .2, .7]) + s * (r_world_body @ axis_body))
                     for s in np.linspace(0, .15, 25)])


class PivotTests(unittest.TestCase):
    def test_recovers_unknown_local_tip_and_unknown_world_pivot(self):
        a, u, c = synthetic_contacts()
        fit = pivot_calibrate(a)
        np.testing.assert_allclose(fit['point_local_m'], u, atol=1e-12)
        np.testing.assert_allclose(fit['fixed_point_world_m'], c, atol=1e-12)
        self.assertLess(fit['rmse_3d_all_mm'], 1e-8)

    def test_rejects_single_axis_rotation_degeneracy(self):
        r = Rotation.from_euler('z', np.linspace(-1, 1, 20)).as_matrix()
        a = np.stack([transform(ri, np.array([.4,.2,.7]) - ri @ [.12,-.03,.08]) for ri in r])
        with self.assertRaisesRegex(ValueError, 'degenerate'):
            pivot_calibrate(a)

    def test_robust_fit_limits_one_slipped_contact_without_hiding_it(self):
        a, u, _ = synthetic_contacts(80)
        a[7,:3,3] += [.03, -.02, .04]
        fit = pivot_calibrate(a, huber_delta_mm=.3)
        self.assertLess(np.linalg.norm(np.array(fit['point_local_m'])-u), .0001)
        self.assertLess(fit['weights'][7], .02)
        self.assertGreater(fit['residuals_3d_mm'][7], 40)
        self.assertEqual(len(fit['residuals_3d_mm']), len(a))

    def test_composition_matches_same_world_point_and_frame(self):
        x = transform(Rotation.from_euler('xyz',[.3,-.5,.7]).as_matrix(), [.04,-.02,.01])
        z = transform(Rotation.from_euler('xyz',[-.7,.6,.2]).as_matrix(), [.1,.04,-.03])
        n = transform(Rotation.from_euler('xyz',[.2,.9,-.4]).as_matrix(), [.4,.2,.7])
        p, result = tcp_from_body(x, z[:3,3], z[:3,:3])
        np.testing.assert_allclose((n @ x) @ result, n @ z, atol=1e-12)
        np.testing.assert_allclose((n @ x) @ np.r_[p,1], n @ z[:,3], atol=1e-12)

    def test_axes_recovered_from_differently_oriented_guided_runs(self):
        truth = Rotation.from_euler('xyz',[-.4,.5,.8]).as_matrix()
        rx = Rotation.from_euler('xyz',[.3,-.7,.9]).as_matrix()
        ry = Rotation.from_euler('xyz',[-.8,.4,.2]).as_matrix()
        ex, _ = translation_axis_in_body(guided_run(rx, truth[:,0]))
        ey, _ = translation_axis_in_body(guided_run(ry, truth[:,1]))
        result, _ = rotation_from_xy(ex, ey)
        np.testing.assert_allclose(result, truth, atol=1e-12)

    def test_rejects_direction_motion_that_rotates(self):
        a = guided_run(np.eye(3), np.array([1,0,0]))
        a[-1,:3,:3] = Rotation.from_euler('z',5,degrees=True).as_matrix()
        with self.assertRaisesRegex(ValueError, 'rotation'):
            translation_axis_in_body(a)

    def test_rejects_inconsistent_direction_datums(self):
        with self.assertRaisesRegex(ValueError, 'inconsistent'):
            rotation_from_xy([1,0,0],[1,1,0])

    def test_point_only_result_does_not_claim_orientation(self):
        a, _, _ = synthetic_contacts()
        result = calibrate({'tcp_definition':'closed tip, test only',
                            'nokov_contact_poses_m':a.tolist(), 'T_body_tracker':np.eye(4).tolist()})
        self.assertEqual(result['status'], 'position_only')
        self.assertNotIn('T_tracker_tcp', result)
        self.assertEqual(result['rotation_provenance'], 'not measured')

    def test_cad_rotation_comparison_is_geodesic_angle(self):
        cad = np.eye(4)
        new = transform(Rotation.from_euler('z',3,degrees=True).as_matrix(), [.001,.002,.002])
        result = compare_with_cad(new[:3,3],new,cad)
        self.assertAlmostEqual(result['translation_distance_mm'],3)
        self.assertAlmostEqual(result['rotation_difference_deg'],3)

    def test_static_aggregation_rejects_a_moving_interval(self):
        a = np.repeat(np.eye(4)[None],10,axis=0)
        a[-1,0,3] = .01
        with self.assertRaisesRegex(ValueError,'moving'):
            stable_pose(a)


if __name__ == '__main__':
    unittest.main()
