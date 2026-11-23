import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from teleop.diagnostics import DiagnosticBuffer
from teleop.tests.test_hommi_motion import robot
from teleop.sdk_backend import FeedbackIK
from teleop.simulation_state import SimulationStateWriter
from teleop.trajectory import Pose


class MappingTests(unittest.TestCase):
    def test_virtual_chassis_lead_is_inverted_at_coherent_accumulator(self):
        r=robot();ik=FeedbackIK(r);ik.base_position_gain=3.
        ik.base_position_lead_s=.02;ik.base_measured_accumulator=np.array([3.,4.,.5])
        feedback=SimpleNamespace(position=[np.array([-10.,-20.,-.8])])
        q=r.configuration.q.copy();r.data.qvel[:]=0.;r.data.qvel[r.base_dids]=[.15,-.06,.12]
        with patch.object(r,'step',return_value=None):
            p,v,_=ik.solve(r.poses(),feedback,1/30)
        # Reconstruct the actual official env's two-stage command pipeline.
        effective=3*(p[-1]+.02*v[-1]-ik.base_measured_accumulator)
        np.testing.assert_allclose(effective,v[-1],atol=1e-12)
        np.testing.assert_array_equal(r.configuration.q,q)

    def test_model_writer_keeps_coherent_chassis_and_actuator_snapshot(self):
        r=robot()
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'state.json';w=SimulationStateWriter(r.model,p,{'command_position_lead_s':.02})
            w.write(r.data,[1.,2.,.3]);s=json.loads(p.read_text())
            np.testing.assert_array_equal(s['chassis_sdk_position'],[1,2,.3])
            np.testing.assert_array_equal(s['ctrl'],r.data.ctrl)
            np.testing.assert_array_equal(s['qacc'],r.data.qacc)
            self.assertEqual(s['contact_gap_tolerance_m'],.0002)


class DiagnosticTests(unittest.TestCase):
    def test_fault_buffer_is_bounded_copied_and_separate_from_demonstrations(self):
        b=DiagnosticBuffer(2,seconds=2);q=np.zeros(2)
        for i in range(6):
            q[:]=i;b.add({'state/model_qpos':q,'time/elapsed_s':i,'input/raw_pose':np.ones((2,7))})
        q[:]=100
        with tempfile.TemporaryDirectory() as td:
            self.assertEqual(list(Path(td).iterdir()),[])
            self.assertEqual(b.save(td,'contact fault',{'qpos':q,'support_wheels':[]}),4)
            with np.load(Path(td)/'fault_trace.npz') as f:
                np.testing.assert_array_equal(f['state/model_qpos'][:,0],[2,3,4,5])
                self.assertNotIn('input/raw_pose',f.files)
            detail=json.loads((Path(td)/'fault_state.json').read_text())
            self.assertEqual(detail['fault_state']['support_wheels'],[])
            self.assertEqual(detail['frames'],4)

    def test_startup_fault_can_be_saved_before_any_command(self):
        with tempfile.TemporaryDirectory() as td:
            self.assertEqual(DiagnosticBuffer(30).save(td,'startup',None),0)
            with np.load(Path(td)/'fault_trace.npz') as f:self.assertEqual(f.files,[])


if __name__=='__main__':unittest.main()
