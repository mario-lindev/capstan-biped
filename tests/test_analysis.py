import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from capstan_biped.analysis import frequency_sweep, summarize
from capstan_biped.sim import Sample, simulate

class AnalysisTests(unittest.TestCase):
    def test_known_trace(self):
        samples = [Sample(0, 1, 0, 2, 3, False), Sample(1, 2, 0, 2, 3, True)]
        m = summarize(samples)
        self.assertAlmostEqual(m.rms_error_rad, (2.5)**.5)
        self.assertEqual(m.peak_error_rad, 2)
        self.assertEqual(m.mechanical_work_abs_j, 6)
        self.assertEqual(m.saturation_fraction, .5)
    def test_bad_trace(self):
        with self.assertRaises(ValueError): summarize([])
        s = Sample(0, 0, 0, 0, 0, False)
        with self.assertRaises(ValueError): summarize([s, s])
    def test_sweep_matches_independent_runs(self):
        results = frequency_sweep([.2, 1], duration=1)
        self.assertEqual(results[1][1], summarize(simulate(duration=1, frequency=1)))
        self.assertEqual([r[0] for r in results], [.2, 1])
    def test_cli_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace, report = Path(tmp)/'trace.csv', Path(tmp)/'report.json'
            subprocess.run([sys.executable, '-m', 'capstan_biped.cli', '--duration', '1',
                            '--output', str(trace), '--report', str(report), '--sweep', '.2', '1'],
                           check=True, capture_output=True, text=True)
            data = json.loads(report.read_text())
            self.assertEqual(len(data['sweep']), 2)
            self.assertEqual(data['metrics']['samples'], 501)
            self.assertTrue(trace.read_text().startswith('time_s,target_rad'))
