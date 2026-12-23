"""portal_core/profiling/analysis.py: summaries, comparison and traces of saved sessions."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from portal_core.profiling import analysis as pa
from tests.fixtures.profile_sessions import US, X, chunk, synthetic_session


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
    """Full-pass series and windowed trace from saved chunks."""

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


class RobotMission(unittest.TestCase):
    """The robot sent after a pass: its updates belong to that pass and are counted on their own."""

    def session(self, tmp: Path, mission_step: dict) -> dict:
        d = tmp / 'mission'
        d.mkdir()
        mark = lambda name, ms: dict(ph='i', name=name, cat='sim', ts=ms * US, pid=1, tid=10, s='t',  # noqa: E731
                                     args=dict(pass_id='pass_0001'))
        ev = [mark('pass_start', 0)]
        ev += [X('step', 10 + k * 100, 100, cat='sim', sim_t=(k + 1) / 60) for k in range(2)]
        ev += [mark('pass_end', 220)]
        for k in range(3):                                             # the robot: 3 updates of 200 ms, 1/60 s each
            t = 300 + k * 200
            ev += [dict(mission_step, ts=t * US, dur=200 * US, **({'args': dict(mission_step['args'], sim_t=5 + (k + 1) / 60)}
                                                                if 'args' in mission_step else {})),
                   X('app_update', t + 1, 150)]
        ev += [X('step', 2000, 100, cat='sim', sim_t=0.1)]           # an update of the next pass, outside the mission
        (d / 'sim-1-0001.trace.json').write_text(json.dumps(chunk('sim', 1, ev)), encoding='utf-8')
        return pa.load_session(d)

    def test_mission_belongs_to_its_pass_and_has_its_own_breakdown(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = self.session(Path(tmp), X('step', 0, 0, cat='sim', phase='mission'))
            self.assertEqual(pa.pass_windows(s['events']), {'pass_0001': (0.0, 900 * US)})
            r = pa.summarise(s, pass_id='pass_0001')
            self.assertEqual(r['sim']['steps'], 2)                     # the pass alone, as the manifest counts it
            self.assertEqual(r['mission']['steps'], 3)
            self.assertEqual(r['mission']['step_ms']['p50'], 200.0)
            self.assertAlmostEqual(r['mission']['rtf_wall'], (2 / 60) / 0.6, places=3)
            self.assertIn('## Robot mission', pa.markdown(r))
            d = pa.pass_detail(s, 'pass_0001')
            self.assertEqual(d['series']['phase'], ['pass'] * 2 + ['mission'] * 3)
            self.assertAlmostEqual(d['duration_s'], 0.9)

    def test_recordings_before_2026_12_23_name_it_mission_step(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = self.session(Path(tmp), X('mission_step', 0, 0, cat='sim'))
            r = pa.summarise(s, pass_id='pass_0001')
            self.assertEqual((r['sim']['steps'], r['mission']['steps']), (2, 3))
            self.assertIsNone(r['mission']['rtf_wall'])               # no sim time was recorded with them
            self.assertEqual(r['mission']['mean_ms_per_step'], {'app_update': 150.0})

    def test_a_pass_without_robot_has_no_mission(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(pa.summarise(pa.load_session(synthetic_session(Path(tmp))), pass_id='pass_0001')['mission'])
