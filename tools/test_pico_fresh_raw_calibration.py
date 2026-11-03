"""Recover a known fresh mount despite separate world frames and clock delays."""
import unittest
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from calibrate_pico_tracker_nokov_fresh_raw import fit_mount,evaluate
from pico_tracker_validation_core import inverse_transform,pose_errors
from apply_pico_mount_to_urdf import marker_sphere


def transform(rotation,translation):
    t=np.eye(4);t[:3,:3]=Rotation.from_rotvec(rotation).as_matrix();t[:3,3]=translation;return t


class FreshRawTests(unittest.TestCase):
    def test_new_mount_and_independent_delays_from_raw_poses(self):
        truth=transform([.08,-.3,.04],[-.003,.004,.012])
        data=[]
        for index,delay in enumerate([.035,-.025]):
            def native(t,phase=index*.37):
                t=np.asarray(t);m=np.repeat(np.eye(4)[None],len(t),axis=0)
                v=np.c_[.5*np.sin(.5*t+phase),.6*np.sin(.7*t),.4*np.cos(.3*t)]
                m[:,:3,:3]=Rotation.from_rotvec(v).as_matrix()
                m[:,:3,3]=np.c_[.15*np.sin(.6*t),.2*np.cos(.45*t+phase),.1*np.sin(.8*t)]
                return m
            times=np.arange(.3,20,.12)
            world=transform([.2,-.1,.8+index*.4],[.2+index*.1,-.4,.8])
            poses=inverse_transform(world)@native(times+delay)@truth
            block=(times//8).astype(int)
            data.append(dict(name=str(index),pt=times,p=SimpleNamespace(matrices=poses),interpolate=native,
                train=np.flatnonzero(block%2==0),validation=np.flatnonzero(block%2==1),all=np.arange(len(times))))
        model=fit_mount(data,'train')
        p,r=pose_errors(truth[None],model['x'][None])
        self.assertTrue(model['diagnostics']['success'])
        self.assertLess(p[0]*1000,.01);self.assertLess(np.degrees(r[0]),.001)
        for index,delay in enumerate([.035,-.025]):
            self.assertAlmostEqual(model['offsets'][str(index)],delay,places=5)
            e=evaluate(data[index],model,'validation')
            self.assertLess(e['position_mm']['p95'],.01)

    def test_marker_is_four_mm_in_metric_geometry(self):
        vertices,_=marker_sphere(2.)
        np.testing.assert_allclose(np.linalg.norm(vertices,axis=1),2.,atol=1e-12)
        np.testing.assert_allclose(np.ptp(vertices,axis=0),[4,4,4],atol=1e-12)


if __name__=='__main__':unittest.main()
