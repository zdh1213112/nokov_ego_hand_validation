"""Known-delay, gap preservation and uninformative-motion regression checks."""
import unittest
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from pico_tracker_validation_core import PoseSeries
from synchronize_pico_nokov_tracker_rotation import masked_signal, correlation, peak


class RotationSyncTests(unittest.TestCase):
    @staticmethod
    def poses(t, physical_t):
        angle = .3*np.sin(2.3*physical_t)+.2*np.sin(5.1*physical_t)+.1*np.sin(.27*physical_t**2)
        q = Rotation.from_rotvec(np.column_stack([angle, angle*.3, angle*0])).as_quat()
        return PoseSeries(np.round(t*1e9).astype(np.int64),np.zeros((len(t),3)),q)

    def test_known_delay_unequal_rates_and_fixed_mount(self):
        pt=np.arange(0,24,1/70);nt=np.arange(0,24,1/90);delay=.027
        p=self.poses(pt,pt);n=self.poses(nt,nt-delay)
        # Fixed world and body changes must not change angle-speed magnitudes.
        q=(Rotation.from_euler('xyz',[.6,-.2,.4])*Rotation.from_quat(n.quaternions_xyzw)*Rotation.from_euler('xyz',[-.3,.8,.1])).as_quat()
        n=PoseSeries(n.timestamps,n.positions_m,q)
        pg,pv,_=masked_signal(p,0,1e-9);ng,nv,_=masked_signal(n,0,1e-9)
        offsets=np.arange(-.1,.1001,.001)
        keep=np.isfinite(pv)&(pg>1)&(pg<23)
        scores=np.array([correlation(pv[keep],np.interp(pg[keep]+b,ng,nv)) for b in offsets])
        fitted,edge=peak(offsets,scores)
        self.assertFalse(edge);self.assertLess(abs(fitted-delay),.002)

    def test_jump_and_missing_interval_stay_masked_after_smoothing(self):
        t=np.arange(0,10,.01);t=t[(t<6)|(t>6.3)]
        p=self.poses(t,t);q=p.quaternions_xyzw.copy()
        q[400:410]=(Rotation.from_quat(q[400:410])*Rotation.from_euler('x',100,degrees=True)).as_quat()
        grid,values,info=masked_signal(PoseSeries(p.timestamps,p.positions_m,q),0,1e-9)
        self.assertGreaterEqual(info['bad_steps'],3)
        self.assertTrue(np.isnan(values[(grid>=3.95)&(grid<=4.15)]).all())
        self.assertTrue(np.isnan(values[(grid>=5.99)&(grid<=6.31)]).all())
        self.assertTrue(np.isfinite(values[(grid>1)&(grid<2)]).all())

    def test_constant_signal_cannot_produce_offset(self):
        self.assertTrue(np.isnan(correlation(np.ones(20),np.ones(20))))
        with self.assertRaises(RuntimeError): peak(np.arange(10),np.full(10,np.nan))

    def test_csv_pipeline_known_clock_offset(self):
        from test_pico_tracker_pipeline import write_pico, write_nokov, motion
        with tempfile.TemporaryDirectory() as directory:
            session=Path(directory)
            with patch('test_pico_tracker_pipeline.motion', side_effect=lambda t, side: motion(t*3, side)):
                write_pico(session, duration_s=48.)
                write_nokov(session, duration_s=48., offset_s=1.7)
            result=subprocess.run([sys.executable, str(Path(__file__).with_name('synchronize_pico_nokov_tracker_rotation.py')),
                '--session-dir',str(session),'--pair','left,serial-left,pico_tracker_left',
                '--pair','right,serial-right,pico_tracker_right',
                '--nokov-rigid-body-csv',str(session/'nokov/nokov_rigid_bodies.csv'),
                '--nokov-time-scale','0.001'],capture_output=True,text=True)
            self.assertIn(result.returncode,(0,1),result.stderr)
            self.assertTrue((session/'synchronization/pico_nokov_sync.json').exists(), result.stderr)
            report=json.loads((session/'synchronization/pico_nokov_sync.json').read_text())
            self.assertLess(abs(report['time_mapping']['b_s']-1.7),.004)
            self.assertGreater(report['quality']['folds']['validation']['blocks'],0)
            self.assertEqual(
                Path(report['nokov_rigid_body_csv']),
                (session/'nokov/nokov_rigid_bodies.csv').resolve(),
            )


if __name__=='__main__': unittest.main()
