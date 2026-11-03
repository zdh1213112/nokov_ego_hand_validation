"""Synthetic recovery checks independent of recorded-session calibration values."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from calibrate_pico_tracker_nokov_multisession import fit, transform_difference
from pico_tracker_validation_core import inverse_transform, pose_errors


def transform(rotvec, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    matrix[:3, 3] = translation
    return matrix


class MultiSessionMountTests(unittest.TestCase):
    def synthetic(self, outliers=False):
        rng = np.random.default_rng(3405)
        truth = dict(head=transform([-.9,.8,-.6],[-.05,.06,-.03]),
                     left=transform([.04,-.05,.06],[-.008,.003,.015]),
                     right=transform([-.05,.09,-.03],[.007,.002,.014]))
        datasets = []
        for session in range(3):
            for side in ['left','right']:
                time = np.arange(90)*.11
                q = np.repeat(np.eye(4)[None],len(time),axis=0)
                q[:,:3,:3] = Rotation.from_rotvec(rng.normal(0,.65,(len(time),3))).as_matrix()
                q[:,:3,3] = rng.normal(0,.1,(len(time),3))
                c = truth['head'] @ q @ inverse_transform(truth[side])
                if outliers:
                    c[:,:3,3] += rng.normal(0,.00015,(len(time),3))
                    c[::15,:3,3] += rng.normal(0,.12,(len(c[::15]),3))
                    c[::15,:3,:3] = Rotation.from_rotvec(rng.normal(0,.4,(len(c[::15]),3))).as_matrix() @ c[::15,:3,:3]
                datasets.append(dict(session=str(session),side=side,c=c,q=q,
                    time=time,active=True,fit_usable=np.ones(len(time),bool)))
        return datasets, truth

    def test_recovers_known_mounts_and_predicts_unseen_recording(self):
        data, truth = self.synthetic()
        initial = {name: np.eye(4) for name in truth}
        fitted, info = fit(data,initial,excluded_session='2')
        self.assertTrue(info['success'])
        for name in truth:
            error=transform_difference(truth[name],fitted[name])
            self.assertLess(error['position_mm'],1e-5)
            self.assertLess(error['rotation_deg'],1e-5)
        for item in data:
            if item['session']=='2':
                position,rotation=pose_errors(item['c']@fitted[item['side']],fitted['head']@item['q'])
                self.assertLess(position.max(),1e-7)
                self.assertLess(rotation.max(),1e-7)

    def test_robust_recovery_with_pose_outliers(self):
        data, truth=self.synthetic(outliers=True)
        initial={name:value.copy() for name,value in truth.items()}
        for value in initial.values():
            value[:3,3] += [.02,-.01,.015]
        fitted,info=fit(data,initial)
        self.assertTrue(info['success'])
        for name in truth:
            error=transform_difference(truth[name],fitted[name])
            self.assertLess(error['position_mm'],2)
            self.assertLess(error['rotation_deg'],.5)


if __name__=='__main__':
    unittest.main()
