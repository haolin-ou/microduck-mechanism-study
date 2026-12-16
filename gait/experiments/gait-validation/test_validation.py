"""Evidence-level checks: sliding and falls must never pass as walking."""
import unittest
import numpy as np
try:
    import validate as v
except ImportError:
    v = None

class EvidenceTests(unittest.TestCase):
    def test_validation_module_exists(self):
        self.assertIsNotNone(v, 'validation implementation missing')

    def test_sliding_is_not_walking(self):
        self.assertIsNotNone(v)
        t = np.arange(0, 5, .02)
        result = v.classify_walk(t, t*.1, np.zeros((len(t),2)), np.ones(len(t)), np.full(len(t),.12))
        self.assertFalse(result['passed'])
        self.assertEqual(result['swing_counts'], [0,0])

    def test_alternating_clearance_and_progress_pass(self):
        self.assertIsNotNone(v)
        t = np.arange(0,5,.02)
        feet = np.column_stack([np.maximum(0,np.sin(t*8))*.01,np.maximum(0,-np.sin(t*8))*.01])
        self.assertTrue(v.classify_walk(t,t*.1,feet,np.ones(len(t)),np.full(len(t),.12))['passed'])

    def test_fall_cannot_be_hidden_by_recovery(self):
        self.assertIsNotNone(v)
        t = np.arange(0,5,.02)
        feet = np.column_stack([np.maximum(0,np.sin(t*8))*.01,np.maximum(0,-np.sin(t*8))*.01])
        upright=np.ones(len(t));upright[50:75]=.1
        self.assertFalse(v.classify_walk(t,t*.1,feet,upright,np.full(len(t),.12))['passed'])

    def test_empty_failure_trace_is_not_a_pass(self):
        result=v.classify_walk([],[],np.empty((0,2)),[],[])
        self.assertFalse(result['passed'])
        self.assertIsNone(result['mean_forward_speed_m_s'])

    def test_synchronous_hopping_is_not_walking(self):
        t=np.arange(0,5,.02)
        height=np.maximum(0,np.sin(t*8))*.01
        result=v.classify_walk(t,t*.1,np.column_stack([height,height]),np.ones(len(t)),np.full(len(t),.12))
        self.assertFalse(result['passed'])

    def test_shell_mass_is_added_not_renormalized(self):
        self.assertIsNotNone(v)
        m0=v.build_model(v.DEFAULT_SOURCE,None)
        m1=v.build_model(v.DEFAULT_SOURCE,v.SHELL_INITIAL)
        self.assertAlmostEqual(float(m1.body_mass.sum()-m0.body_mass.sum()),.020,places=8)
        self.assertEqual(m0.nv,m1.nv)
        self.assertEqual(m0.nu,14)
        self.assertEqual(m1.jnt_type[0],0)

if __name__=='__main__': unittest.main()
