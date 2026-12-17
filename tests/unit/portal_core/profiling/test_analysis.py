"""portal_core/profiling/analysis.py: summaries, comparison and traces of saved sessions."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from portal_core.profiling import analysis as pa
from tests.fixtures.profile_sessions import US, synthetic_session


class Analysis(unittest.TestCase):
    def test_summary_of_a_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            self.assertEqual({m['process'] for m in s['processes'].values()}, {'sim', 'gateway'})
            self.assertEqual(pa.pass_windows(s['events']), {'pass_0001': (0.0, 420 * US)})
            r = pa.summarise(s, pass_id='pass_0001')
            self.assertEqual(r['spans']['sim']['step']['count'], 4)           # the step after pass_end is excluded
            self.assertEqual(r['spans']['gateway']['fusion.process'], dict(count=2, total=20.0, mean=10.0, p50=10.0,
                                                                           p95=11.8, p99=11.96, max=12.0))
            self.assertEqual(r['latency']['gateway']['scan.publish_to_gateway']['p50'], 3.0)
            self.assertEqual(r['counters']['gateway']['gpu0']['memory_used_mib'], dict(count=2, min=5000.0, mean=5500.0, max=6000.0))
            sim = r['sim']
            self.assertEqual(sim['steps'], 4)
            self.assertEqual(sim['mean_ms_per_step'], {'app_update': 80.0, 'capture_check': 2.0, 'lidar.callback': 10.0, 'pose': 1.0})
            self.assertNotIn('lidar.returns', sim['mean_ms_per_step'])          # other thread
            self.assertAlmostEqual(sim['unaccounted_ms_per_step'], 17.0)        # 100 - (1 + 80 + 2); nested callback not summed
            self.assertAlmostEqual(sim['sim_s'], 3 / 60, places=4)
            self.assertAlmostEqual(sim['rtf_wall'], (3 / 60) / 0.4, places=3)
            self.assertAlmostEqual(sim['rtf_steps'], (3 / 60) / (0.4 * 3 / 4), places=3)
            self.assertEqual(len(sim['slowest']), 4)
            whole = pa.summarise(s)
            self.assertEqual(whole['spans']['sim']['step']['count'], 5)
            with self.assertRaises(KeyError):
                pa.summarise(s, pass_id='pass_9999')

    def test_markdown_merge_compare_and_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            r = pa.summarise(s, pass_id='pass_0001')
            check = pa.loop_timing_check(r, dict(app_update_ms_per_update=80.8, updates=4))
            self.assertAlmostEqual(check['relative_difference'], 0.0099, places=4)
            md = pa.markdown(r, check=check)
            for section in ('## Processes', '## Simulator loop', '## End-to-end latency', '## Spans', '## Counters',
                            '## Cross-check with the manifest', 'RTF'):
                self.assertIn(section, md)
            merged = pa.merged_trace(s)
            json.dumps(merged)
            self.assertEqual(sum(e['ph'] == 'M' for e in merged['traceEvents']), 2)
            c = pa.compare(r, pa.summarise(s))
            self.assertEqual(c['gpu_memory_peak_mib'], {'gpu0': dict(a=6000.0, b=6000.0)})
            row = next(x for x in c['rows'] if x['name'] == 'step')
            self.assertEqual((row['a_count'], row['b_count']), (4, 5))
            self.assertIn('Δ', pa.compare_markdown(c))
            self.assertIsNone(pa.loop_timing_check(dict(sim=None), {}))

    def test_empty_directory_fails_loudly(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                pa.load_session(Path(tmp))


class HistoryAnalysis(unittest.TestCase):
    """B2 (2026-12-16): full-pass series and windowed trace from saved chunks (profile_analysis)."""

    def test_pass_detail_series_and_trace(self):
        from portal_core.profiling import analysis as pa
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            d = pa.pass_detail(s, 'pass_0001')
            json.dumps(d)
            self.assertEqual(d['t0_us'], 0.0)
            self.assertAlmostEqual(d['duration_s'], 0.42)
            ser = d['series']
            self.assertEqual(len(ser['ms']), 4)
            self.assertEqual(ser['t_s'], [0.11, 0.21, 0.31, 0.41])             # update end times after the pass start
            self.assertEqual(ser['stack']['render'], [70.0] * 4)              # app_update 80 minus lidar.callback 10
            self.assertEqual(ser['stack_mean_ms']['capture_check'], 2.0)
            self.assertEqual(d['summary']['sim']['steps'], 4)
            whole = pa.pass_detail(s, None)
            self.assertEqual(len(whole['series']['ms']), 5)
            tr = pa.windowed_trace(s, 'pass_0001')
            self.assertEqual(sum(1 for e in tr['traceEvents'] if e['name'] == 'step'), 4)
            self.assertEqual(tr['otherData']['pass_id'], 'pass_0001')
            with self.assertRaises(KeyError):
                pa.windowed_trace(s, 'pass_9999')
