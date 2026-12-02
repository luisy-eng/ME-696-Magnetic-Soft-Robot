"""Synthetic-data code tests. These are NOT experimental measurements."""
import unittest
from pathlib import Path
import importlib.util
p=Path(__file__).resolve().parents[1]/'scripts'/'compare_model_to_experiment.py'
spec=importlib.util.spec_from_file_location('compare',p)
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

class ComparisonTests(unittest.TestCase):
    def test_perfect_alignment_and_offset(self):
        exp=[{'trial_id':'T','time_s':str(t),'x_mm':str(10+t*2),'end_to_end_mm':str(3+t)} for t in (0.,0.5,1.)]
        sim=[{'t_s':str(t),'x_mm':str(20+t*2),'end_to_end_mm':str(3+t)} for t in (0.,1.)]
        groups=mod.compare(exp,sim,'T')
        self.assertEqual(len(groups),2)
        for _, stats, _ in groups: self.assertAlmostEqual(stats['rmse_mm'],0.)
    def test_missing_data_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'No experimental rows'):
            mod.compare([],[], 'T01')
    def test_unmatched_time_is_excluded(self):
        exp=[{'trial_id':'T','time_s':str(t),'x_mm':str(t),'end_to_end_mm':''} for t in (0.,1.,2.)]
        sim=[{'t_s':str(t),'x_mm':str(t),'end_to_end_mm':'3'} for t in (0.,1.)]
        groups=mod.compare(exp,sim,'T')
        self.assertEqual(groups[0][1]['n'],2)
    def test_nonzero_start_for_travel_rejected(self):
        exp=[{'trial_id':'T','time_s':'0.5','x_mm':'0.4','end_to_end_mm':''}]
        sim=[{'t_s':'0','x_mm':'0','end_to_end_mm':'3'}, {'t_s':'1','x_mm':'1','end_to_end_mm':'3'}]
        with self.assertRaisesRegex(ValueError, 'requires t=0'):
            mod.compare(exp,sim,'T')

if __name__=='__main__':unittest.main()
