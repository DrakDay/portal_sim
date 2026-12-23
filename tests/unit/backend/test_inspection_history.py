"""backend/inspection_history.py: archived reports and photos, and nothing else on disk."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from backend.inspection_history import InspectionHistory
from tests.fixtures.rgb_recording import rgb_run
from tests.fixtures.thermal_stream import thermal_run

INSP = 'insp_20260101_000000'
FINDING = dict(id='f1', type='bearing_overheat', component='bearing', location='axle_1_left', value=70.5, threshold=38.8,
               unit='C', evidence=dict(part='bearing_1_left'))


def report(inspection_id=INSP, *, pass_id='pass_1', started=100.0, images=None, final=None) -> dict:
    return dict(schema='portal_sim.inspection_report/2', inspection_id=inspection_id, pass_id=pass_id, source='live',
                state='archived', end_reason='done', times=dict(started_wall=started, archived_wall=started + 60),
                findings=dict(initial=[FINDING], final=[FINDING] if final is None else final, gaps=[]), rounds=[],
                missions=[] if images is None else [dict(n=1, images=images)], conclusion=None, limitations=[])


class History(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.runs = Path(tmp.name) / 'runs'
        self.history = InspectionHistory([self.runs], 'inspections')

    def write(self, r: dict) -> Path:
        d = self.runs / 'inspections' / r['inspection_id']
        d.mkdir(parents=True, exist_ok=True)
        (d / 'report.json').write_text(json.dumps(r), encoding='utf-8')
        return d

    def with_photos(self) -> Path:
        base = f'inspections/{INSP}/images/wp_1'
        d = self.write(report(images=dict(wp_1=dict(rgb=f'{base}_rgb.png', thermal=f'{base}_thermal.png')))) / 'images'
        d.mkdir()
        for name in ('rgb', 'thermal', 'thermal_view'):
            (d / f'wp_1_{name}.png').write_bytes(name.encode())
        (d / 'wp_1.json').write_text(json.dumps(dict(rgb=dict(hfov_deg=46.0), thermal=dict(apparent_c=dict(max=70.6)),
                                                     pose=dict(zoom=1.5))), encoding='utf-8')
        return d

    def test_the_list_is_newest_first_with_what_a_card_shows(self):
        self.write(report())
        self.write(report('insp_20260102_000000', pass_id='pass_2', started=200.0))
        (self.runs / 'pass_1').mkdir()
        (self.runs / 'pass_1' / 'manifest.json').write_text('{}', encoding='utf-8')
        cards = self.history.list()['inspections']
        self.assertEqual([(c['pass_id'], c['recorded'], c['view_recorded']) for c in cards],
                         [('pass_2', False, False), ('pass_1', True, False)])
        self.assertEqual(cards[0]['findings'][0]['value'], 70.5)

    def test_a_broken_report_does_not_hide_the_others(self):
        self.write(report())
        self.write(report('insp_x'))
        (self.runs / 'inspections' / 'insp_x' / 'report.json').write_text('{"half', encoding='utf-8')
        self.assertEqual([c['inspection_id'] for c in self.history.list()['inspections']], [INSP])

    def test_an_inspection_without_reports_directory_lists_nothing(self):
        self.assertEqual(self.history.list(), dict(inspections=[]))

    def test_detail_has_the_photos_that_exist_and_the_log_without_the_views(self):
        self.with_photos()
        log = self.runs / 'inspections' / INSP / 'decisions.jsonl'
        log.write_text('{"kind": "opened", "wall": 1}\n{"kind": "view", "wall": 2}\n{"kind": "round", "wall": 3}\n', encoding='utf-8')
        d = self.history.detail(INSP)
        self.assertEqual([e['kind'] for e in d['log']], ['opened', 'round'])
        self.assertEqual(d['photos'], [dict(mission=1, waypoint='wp_1', pose=dict(zoom=1.5),
                                            kinds=dict(rgb=dict(hfov_deg=46.0), thermal=dict(apparent_c=dict(max=70.6))))])

    def test_the_thermal_photo_is_served_as_its_coloured_picture(self):
        self.with_photos()
        self.assertEqual(self.history.photo(INSP, 1, 'wp_1', 'thermal').read_bytes(), b'thermal_view')
        self.assertEqual(self.history.photo(INSP, 1, 'wp_1', 'rgb').read_bytes(), b'rgb')

    def test_only_photos_the_report_names_and_only_below_the_run_roots(self):
        (self.runs.parent / 'secret.png').parent.mkdir(exist_ok=True)
        (self.runs.parent / 'secret.png').write_bytes(b'x')
        self.write(report(images=dict(wp_1=dict(rgb='../secret.png', thermal='gone_thermal.png'))))
        for mission, waypoint, kind in ((1, 'wp_1', 'rgb'), (1, 'wp_1', 'thermal'), (1, 'wp_2', 'rgb'), (2, 'wp_1', 'rgb')):
            with self.assertRaises(FileNotFoundError):
                self.history.photo(INSP, mission, waypoint, kind)

    def test_a_gantry_picture_is_the_last_recorded_frame_up_to_that_time(self):
        run, _, _ = rgb_run(self.runs)                                        # one rgb_top frame at 1.0 s
        self.write(report(pass_id=run.pass_id))
        self.assertEqual(self.history.gantry_picture(INSP, 'rgb_top', 2.0)[:2], b'\xff\xd8')
        for stream, t in (('rgb_top', 0.5), ('lidar_left', 2.0), ('truth', 2.0)):
            with self.assertRaises(FileNotFoundError):
                self.history.gantry_picture(INSP, stream, t)

    def test_the_best_view_of_a_heat_finding_is_the_frame_that_shows_its_temperature(self):
        run = thermal_run(self.runs)                                          # 20 C at 1.0 s, one degree more every 1/30 s
        def best(value, **evidence):
            finding = dict(FINDING, value=value, threshold=21.0, evidence=dict(streams=['lidar_left', 'thermal_left'], **evidence))
            self.write(report(pass_id=run.pass_id, final=[finding]))
            return self.history.detail(INSP)['best_views']
        self.assertAlmostEqual(best(23.0, t_first=1.0, t_last=1.2)['f1'], 1.1)
        self.assertEqual(best(23.0, t_first=1.0, t_last=1.05), {})            # not seen at that temperature
        self.assertEqual(best(23.0), {})                                      # no evidence times

    def test_an_unsaved_pass_has_no_gantry_pictures(self):
        self.write(report())
        with self.assertRaises(FileNotFoundError):
            self.history.gantry_picture(INSP, 'rgb_top', 2.0)

    def test_ids_are_validated(self):
        for bad in ('../insp_1', 'pass_1', '', None):
            with self.assertRaises(ValueError):
                self.history.detail(bad)
        with self.assertRaises(FileNotFoundError):
            self.history.detail('insp_none')


if __name__ == '__main__':
    unittest.main()
