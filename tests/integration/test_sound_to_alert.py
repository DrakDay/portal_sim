"""Synthetic arrays and a box cart, through the gateway: an injected sound becomes an alert and a sound image.

The audio is held back until every scan is fused, which is the hard order: the conclusion must arrive as an update.
"""
from __future__ import annotations

import copy
import time
import unittest

import numpy as np

from backend.fusion_worker import FusionWorker
from backend.sources.protocol import audio_message, meta_message
from backend.state import LIVE, GatewayState
from portal_core import LIDAR_DTYPE
from tests.fixtures.acoustic_pass import record, sound_defect
from tests.fixtures.live_session import instruments
from tests.fixtures.repository import CFG

WAIT_S = 60.0


def scans(plan):
    """A box of points moving as planned, seen by both LiDARs at 10 Hz in the portal frame."""
    rng = np.random.default_rng(7)
    body = np.column_stack([rng.uniform(-0.38, 0.38, 400), rng.uniform(-0.45, 0.45, 400), rng.uniform(0.02, 0.27, 400)])
    for k in range(int((plan.t_move1 - plan.window[0]) / 0.1)):
        t0 = plan.window[0] + 0.1 * k
        for stream, offset in (('lidar_left', 0.085), ('lidar_right', 0.015)):
            pts = np.zeros(len(body), LIDAR_DTYPE)
            pts['t'] = t0 + offset
            pts['x'], pts['y'], pts['z'] = body[:, 0] + plan.cart_x(t0 + offset), body[:, 1], body[:, 2]
            pts['ring'], pts['intensity'] = np.arange(len(body)) % 64, 0.4
            yield dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=time.time())


class SoundToAlert(unittest.TestCase):
    def test_late_sound_updates_the_alert_and_the_browser_gets_its_image(self):
        cfg = copy.deepcopy(CFG.as_dict())
        cfg['sensors']['acoustic']['decimation'] *= 2
        cap, manifest, blocks = record([sound_defect('noisy_bearing', 1, 'left', 80)], cfg=cfg)
        for s in ('lidar_left', 'lidar_right'):
            manifest['devices'][s] = dict(kind='lidar', scan_period_ns=100_000_000,
                                          emitter_elevation_deg_attr=list(np.linspace(-44.5, 44.5, 64)),
                                          hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10.0))
            manifest['calibration'][s] = dict(frame_id=s, sensor_to_portal=np.eye(4).tolist())
        fusion_cfg = copy.deepcopy(cfg['fusion'])
        fusion_cfg['lidar_online']['segmentation']['enabled'] = False
        state, events, results = GatewayState(LIVE, instruments(), viewer_cfg=CFG.viewer), [], []

        def on_result(result, cloud, acq):
            events.extend(state.on_fusion(result, cloud, acq))
            results.append(state.fusion_last)

        worker = FusionWorker(cfg['sensors']['lidar'], fusion_cfg, cfg['portal'], None, cloud_every_scans=10 ** 6,
                              cloud_max_points=10, on_result=on_result)
        self.addCleanup(worker.close)
        meta = meta_message(manifest, 'g', 1)
        state.on_meta(meta['meta'], meta['acq'])
        worker.new_epoch(meta['meta'], meta['acq'])
        n = 0
        for scan in scans(cap.plan):
            worker.submit(scan, meta['acq'])
            n += 1
        self.wait(lambda: len(results) >= n)
        self.assertEqual(results[-1]['alert']['defects'], [])
        self.assertTrue(results[-1]['acoustic_coverage']['acoustic_left']['waiting'], 'silence is not yet health')
        for b in blocks:
            msg = audio_message(b.stream, b.entry, b.samples, 'g', 1, wall=time.time())
            state.on_audio(msg)
            worker.submit_audio(msg, msg['acq'])
        self.wait(lambda: not any(c['waiting'] for c in results[-1]['acoustic_coverage'].values()))
        self.assertEqual([(d['type'], d['location']) for d in results[-1]['alert']['defects']],
                         [('abnormal_sound', 'axle_1_left')])
        self.assertEqual(worker.errors, 0)
        health = state.health()['devices']['acoustic_left']
        self.assertEqual((health['received'], health['missing']), (cap.blocks, 0))
        worker.submit(scan, meta['acq'])                       # images travel with the next scan's result
        self.wait(lambda: any(e == 'acoustic' for e, _ in events))
        self.assertEqual(set(state.snapshot()['acoustic']), {'acoustic_left', 'acoustic_right'})
        self.assertNotIn('acoustic_images', state.fusion_last)

    def wait(self, ready):
        end = time.monotonic() + WAIT_S
        while not ready():
            self.assertLess(time.monotonic(), end, 'timed out')
            time.sleep(0.02)


if __name__ == '__main__':
    unittest.main()
