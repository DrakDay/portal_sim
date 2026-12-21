"""backend/fusion_worker.py: fusion on its own thread; results and clouds are relayed, never computed here."""
from __future__ import annotations

import base64
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.live_session import A1, A2, META, PRESETS, instruments, points, scan_msg, wait_until
from tests.fixtures.repository import CFG, without_segmentation


def _with_segmentation_off(fusion_cfg: dict) -> dict:
    """fusion config with object segmentation disabled (see tests.fixtures.repository.without_segmentation).

    The cases below drive the pipeline with synthetic point bodies standing in for the cart. Segmentation
    groups whole scans into objects and tells them apart by how fast each travels, which a sparse
    synthetic body cannot exercise; these cases test motion, accumulation and the stages after them.
    Segmentation is covered against recorded scans in tests/unit/fusion/lidar/test_segmentation.py.
    """
    return {**fusion_cfg, 'lidar_online': without_segmentation(fusion_cfg['lidar_online'])}



class FusionWorkerTests(unittest.TestCase):
    def test_every_scan_is_fused_and_epochs_reset(self):
        from fusion.lidar.accumulation import cloud_dimensions
        from backend.fusion_worker import FusionWorker
        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=cfg['portal']['cart']['width_y'], height=cfg['portal']['cart']['height']),
                      envelope=cfg['portal']['envelope'])
        results = []
        w = FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None, cloud_every_scans=4, cloud_max_points=100,
                         on_result=lambda r, c, a: results.append((r, c)))
        self.addCleanup(w.close)
        w.new_epoch(META, A1)
        for k in range(8):
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.1 * k, t_end=0.1 * k + 0.1), points=points(50, 0.1 * k),
                          published_wall=time.time()), A1)
        w.submit(dict(stream='lidar_left', entry=dict(t_start=9.0, t_end=9.1), points=points(), published_wall=time.time()), A2)
        self.assertTrue(wait_until(lambda: len(results) == 8 and w.backlog() == 0))
        self.assertEqual(w.errors, 0)
        self.assertEqual([r['t_start'] for r, _ in results], [0.1 * k for k in range(8)])   # stale-epoch scan ignored
        self.assertEqual(sum(c is not None for _, c in results), 2)
        self.assertAlmostEqual(cloud_dimensions(np.array([[0, 0, 0, 0], [1, 2, 3, 1]], float), (0.0, 100.0))['height_m'], 3.0)
        self.assertIsNone(cloud_dimensions(np.zeros((0, 4)), (0.5, 99.5)))

    def test_fusion_worker_preserves_bit_identical_online_fusion_estimates(self):
        from fusion.lidar.accumulation import cloud_dimensions
        from fusion.online import OnlineLidarFusion
        from backend.fusion_worker import FusionWorker

        cdict = CFG.as_dict()
        lidar_cfg = cdict['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cdict['portal']['cart']['width_y'],
                                    height=cdict['portal']['cart']['height']),
                          envelope=cdict['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_synth_eq',
            'devices': {
                s: {'kind': 'lidar', 'scan_period_ns': 100_000_000, 'emitter_elevation_deg_attr': elev,
                    'hardware': {'channels': 64, 'min_range_m': 0.0, 'rotation_hz': 10.0}}
                for s in ('lidar_left', 'lidar_right')
            },
            'calibration': {
                s: {'frame_id': f'portal/{s}', 'sensor_to_portal': np.eye(4).tolist()}
                for s in ('lidar_left', 'lidar_right')
            },
        }
        rng = np.random.default_rng(7)
        body = np.column_stack([rng.uniform(-0.4, 0.4, 240), rng.uniform(-0.3, 0.3, 240), rng.uniform(0.05, 0.25, 240)])
        scans = []
        for w in range(8):
            t0 = 1.0 + 0.1 * w
            for stream, offset_s in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + offset_s + np.linspace(-0.005, 0.005, len(body))
                pts = np.zeros(len(body), LIDAR_DTYPE)
                pts['x'] = body[:, 0] + 0.25 * (t_pts - 1.0)
                pts['y'] = body[:, 1]
                pts['z'] = body[:, 2]
                pts['t'] = t_pts
                pts['ring'] = np.arange(len(body)) % 64
                pts['intensity'] = 0.4
                scans.append(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))

        pcts = CFG.fusion.lidar_online.extent_percentiles
        direct = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(cdict['fusion']), portal_cfg, None)
        direct_results = [direct.process(sc) for sc in scans]
        direct_dims = cloud_dimensions(direct.cart_cloud(), pcts)

        emitted = []
        worker = FusionWorker(lidar_cfg, _with_segmentation_off(cdict['fusion']), portal_cfg, None, cloud_every_scans=10,
                              cloud_max_points=5000, on_result=lambda res, cloud, acq: emitted.append(res))
        try:
            acq = dict(generation='g1', epoch=1)
            worker.fusion = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(cdict['fusion']), portal_cfg, None)
            worker.acq = acq
            for sc in scans:
                worker._process(sc, acq)
            worker_dims = worker.fusion.cart_dimensions()
        finally:
            worker.close()

        self.assertEqual(len(emitted), len(direct_results))
        for d_res, w_res in zip(direct_results, emitted):
            self.assertEqual(w_res['v_est'], d_res['v_est'])
            self.assertEqual(w_res['v_scan'], d_res['v_scan'])
            self.assertEqual(w_res['foreground'], d_res['foreground'])
            self.assertEqual(w_res['accumulated'], d_res['accumulated'])
            self.assertEqual(w_res['displacement'], d_res['displacement'])
            self.assertEqual(w_res['track_displacement'], d_res['track_displacement'])
            self.assertEqual(w_res['track_t'], d_res['track_t'])
        self.assertEqual(worker_dims, direct_dims)

    def test_fusion_worker_cloud_max_hz_throttles_cloud_only_not_results(self):
        from backend.fusion_worker import FusionWorker

        class FakeFusion:
            def __init__(self):
                self.source_names = ['lidar_left']
                self.n = 0

            def process(self, scan):
                self.n += 1
                t = float(scan['entry']['t_end'])
                return dict(stream=scan['stream'], t_start=t - 0.1, t_end=t, points=10, foreground=5,
                            v_scan=0.25, v_est=0.25, displacement=0.25 * t, track_displacement=0.25 * t,
                            track_t=t, bbox_portal=dict(min=[0.0, -0.4, 0.0], max=[1.0, 0.4, 0.3]),
                            accumulated=self.n * 10, proc_s=0.001, latency_s=0.002)

            def cart_cloud(self):
                return np.array([[0.1, 0.0, 0.2, 0.0]], dtype=np.float32)

        now = [100.0]
        emitted = []
        done = threading.Event()
        worker = FusionWorker(
            CFG.as_dict()['sensors']['lidar'], _with_segmentation_off(CFG.as_dict()['fusion']), CFG.as_dict()['portal'], None,
            cloud_every_scans=1, cloud_max_points=1000, cloud_max_hz=1.0,
            on_result=lambda res, cloud, acq: (emitted.append((res, cloud, acq)), done.set()),
            clock=lambda: now[0],
        )
        try:
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            worker.fusion = FakeFusion()
            # 1st scan at t=100.0 -> first cloud emitted
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1)), acq)
            # 2nd scan at t=100.4 (within 1.0 s window) -> result emitted, cloud throttled
            now[0] = 100.4
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.1, t_end=0.2)), acq)
            # 3rd scan at t=101.05 (>= 1.0 s elapsed) -> result + cloud emitted
            now[0] = 101.05
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.2, t_end=0.3)), acq)
        finally:
            worker.close()

        self.assertEqual(len(emitted), 3)
        self.assertIsNotNone(emitted[0][1])
        self.assertIsNone(emitted[1][1])
        self.assertIsNotNone(emitted[2][1])
        # Every scan's fusion pose/result is emitted unchanged regardless of cloud throttling
        self.assertEqual([r['processed'] for r, _, _ in emitted], [1, 2, 3])
        self.assertTrue(all(r['v_est'] == 0.25 and r['bbox_portal'] is not None for r, _, _ in emitted))

    def test_final_cloud_is_published_after_the_last_scan_and_dropped_on_reset(self):
        import backend.fusion_worker as fw
        published, state = [], dict(pending=0, drained=0, discarded=0)

        class FakeFusion:
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            @property
            def pending_colour(self):
                return state['pending']

            def process(self, scan):
                state['pending'] = 1                                       # last scan's colour still decoding
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=1, foreground=1, v_scan=0.2,
                            v_est=0.2, accumulated=1, proc_s=0.001, latency_s=0.0, colour=dict(deferred=True))

            def drain_colour(self):
                if state['pending'] and state.get('ready'):
                    state['pending'], state['drained'] = 0, state['drained'] + 1
                    return 1
                return 0

            def discard_colour(self):
                n, state['pending'] = state['pending'], 0
                state['discarded'] += n
                return n

            def coloured_cart_cloud(self):
                rows = np.array([[0.0, 0, 0, 0]])
                return rows, dict(rgb=np.array([[9, 9, 9]], np.uint8), coloured=np.array([True]),
                                  range_m=np.array([0.5]), count=np.array([1]), summary=dict(coverage=1.0))

            def cart_cloud(self):
                return np.array([[0.0, 0, 0, 0]])

            def close(self):
                pass

        cfg = load_config().as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        acq1, acq2 = dict(generation='g', epoch=1), dict(generation='g', epoch=2)
        with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
            w = fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None, cloud_every_scans=100,
                                cloud_max_points=10, on_result=lambda r, c, a: published.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq1)
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq1)
            for _ in range(300):
                if published:
                    break
                time.sleep(0.01)
            self.assertEqual(published[0][1], None)                          # scan result, no cloud yet
            state['ready'] = True                                            # decode finishes; no further scan
            for _ in range(300):
                if len(published) > 1:
                    break
                time.sleep(0.01)
            result, cloud, acq = published[1]
            self.assertIsNone(result)
            self.assertEqual(acq, acq1)                                      # original acquisition identity
            self.assertEqual(cloud['colour']['coverage'], 1.0)
            # Reset while colour is pending: dropped with a count, never published under the new epoch.
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.2, t_end=0.3), published_wall=None), acq1)
            state['ready'] = False
            for _ in range(300):
                if len(published) > 2:
                    break
                time.sleep(0.01)
            w.new_epoch(dict(pass_id='p2', devices={'x': 1}), acq2)
            for _ in range(300):
                if w.colour_dropped:
                    break
                time.sleep(0.01)
            time.sleep(0.2)
        self.assertEqual((w.colour_dropped, state['discarded']), (1, 1))
        self.assertFalse([p for p in published if p[2] == acq2])


def drain(client):
    out = []
    while (item := client.get(0)) is not None:
        out.append(item)
    return out


class ObsoleteFusionResultTests(unittest.TestCase):
    """A fusion result still in flight when a reset arrives must not appear as the new epoch's result."""

    def test_result_finishing_after_reset_is_rejected(self):
        from unittest.mock import patch

        import backend.fusion_worker as fw
        from backend.app import Gateway
        entered, release = threading.Event(), threading.Event()

        class BlockingFusion:                              # stands in for OnlineLidarFusion; blocks inside process()
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            def process(self, scan):
                entered.set()
                release.wait(5)
                return dict(stream=scan['stream'], t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'],
                            points=1, foreground=1, v_scan=1.0, v_est=1.0, accumulated=1, proc_s=0.001, latency_s=0.001)

            def cart_cloud(self):
                return np.zeros((0, 4))

        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        with patch.object(fw, 'OnlineLidarFusion', BlockingFusion):
            g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(),
                        fusion_factory=lambda cb: fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None,
                                                                  cloud_every_scans=1, cloud_max_points=10, on_result=cb))
            self.addCleanup(g.fusion.close)
            g.on_message(dict(type='meta', meta=META, epoch=1, acq=A1))
            g.on_message(scan_msg('lidar_left', 7.0, 1000.0, acq=A1))
            self.assertTrue(entered.wait(5))               # epoch-1 scan is being fused
            client = g.hub.connect()
            g.on_message(dict(type='meta', meta=dict(META, pass_id=None), epoch=2, acq=A2))   # reset acknowledged meanwhile
            release.set()
            self.assertTrue(wait_until(lambda: g.fusion.backlog() == 0))
            time.sleep(0.2)                                # let the (possibly late) result callback finish
        snap = g.snapshot()
        self.assertEqual((snap['epoch'], snap['fusion'], snap['fusion_cloud']), (2, None, None))
        self.assertNotIn('fusion', [e for e, _ in drain(client)])


class RemovedBackgroundLayer(unittest.TestCase):
    """The removed-background layer is optional and never blocks a fusion result."""

    def test_fusion_worker_removed_bg_exception_still_emits_result(self):
        from backend.fusion_worker import FusionWorker

        emitted = []
        worker = FusionWorker(CFG.as_dict()['sensors']['lidar'], _with_segmentation_off(CFG.as_dict()['fusion']),
                              dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                              background=object(), cloud_every_scans=10, cloud_max_points=100,
                              max_background_points=100, want_removed_bg=lambda: True,
                              on_result=lambda res, cloud, acq: emitted.append((res, cloud, acq)))
        try:
            class _StubFusion:
                source_names = ['lidar_left']

                def process(self, scan):
                    return dict(stream=scan['stream'], t_start=1.0, t_end=1.1, points=100, foreground=42,
                                v_scan=0.25, v_est=0.25, displacement=0.30, track_displacement=0.30, track_t=1.05,
                                bbox_portal=dict(frame='portal', min=[0.0, -0.4, 0.0], max=[0.6, 0.4, 0.25],
                                                 center=[0.3, 0.0, 0.125], length_m=0.6, width_m=0.8, height_m=0.25,
                                                 v_est=0.25, v_scan=0.25, t=1.1, source='fusion_estimate'),
                                accumulated=50, proc_s=0.002, latency_s=0.003)

                def cart_cloud(self):
                    return np.array([[-0.3, -0.4, 0.0, 0.0], [0.3, 0.4, 0.25, 0.0]], dtype=np.float64)

                def last_removed_background(self):
                    raise RuntimeError('forced removed_bg display error')

            worker.fusion = _StubFusion()
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            with self.assertLogs('backend.fusion_worker', level='WARNING') as cm:
                worker._process(dict(stream='lidar_left'), acq)
            self.assertTrue(any('removed_bg display prep failed' in m for m in cm.output))
            self.assertEqual(len(emitted), 1)
            res, _cloud, got_acq = emitted[0]
            self.assertEqual(got_acq, acq)
            self.assertEqual(res['v_est'], 0.25)
            self.assertEqual(res['foreground'], 42)
            self.assertIsNotNone(res['bbox_portal'])
            self.assertIsNone(res['removed_bg'])
            self.assertEqual(worker.errors, 0)
            self.assertGreaterEqual(res['proc_ms'], 2.0)
        finally:
            worker.close()

    def test_fusion_worker_removed_bg_on_demand_and_requires_max_points(self):
        from backend.app import Gateway
        from backend.fusion_worker import FusionWorker

        with self.assertRaisesRegex(ValueError, 'max_background_points'):
            FusionWorker(CFG.as_dict()['sensors']['lidar'], _with_segmentation_off(CFG.as_dict()['fusion']),
                         dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                         background=object(), cloud_every_scans=10, cloud_max_points=100,
                         max_background_points=None, on_result=lambda *a: None)

        requested = [False]
        emitted = []
        bg_calls = [0]
        worker = FusionWorker(CFG.as_dict()['sensors']['lidar'], _with_segmentation_off(CFG.as_dict()['fusion']),
                              dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                              background=object(), cloud_every_scans=10, cloud_max_points=100,
                              max_background_points=100, want_removed_bg=lambda: requested[0],
                              on_result=lambda res, cloud, acq: emitted.append(res))
        try:
            class _StubFusion:
                source_names = ['lidar_left']

                def process(self, scan):
                    return dict(stream=scan['stream'], t_start=1.0, t_end=1.1, points=10, foreground=5,
                                v_scan=0.2, v_est=0.2, displacement=0.1, track_t=1.05,
                                accumulated=5, proc_s=0.001, latency_s=0.001)

                def cart_cloud(self):
                    return np.empty((0, 4), dtype=np.float64)

                def last_removed_background(self):
                    bg_calls[0] += 1
                    return np.array([[0.0, 0.1, 0.2], [0.1, 0.2, 0.3]], dtype=np.float64)

            worker.fusion = _StubFusion()
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            worker._process(dict(stream='lidar_left'), acq)
            self.assertEqual(bg_calls[0], 0)
            self.assertIsNone(emitted[-1]['removed_bg'])

            requested[0] = True
            worker._process(dict(stream='lidar_left'), acq)
            self.assertEqual(bg_calls[0], 1)
            self.assertEqual(emitted[-1]['removed_bg']['points'], 2)
            self.assertEqual(emitted[-1]['removed_bg']['shown'], 2)
        finally:
            worker.close()

        gw = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        code, body = gw.set_display_options({'removed_bg': True})
        self.assertEqual((code, body['removed_bg']), (200, True))
        self.assertTrue(gw.removed_bg_requested)
        gw.state.last_removed_bg['lidar_left'] = {'points': 2}
        code, body = gw.set_display_options({'removed_bg': False})
        self.assertEqual((code, body['removed_bg']), (200, False))
        self.assertEqual(gw.state.last_removed_bg, {})
        code, _ = gw.set_display_options({'removed_bg': 'yes'})
        self.assertEqual(code, 400)
        code, body = gw.set_display_options({'removed_bg': True, 'unknown_field': 123})
        self.assertEqual(code, 400)
        self.assertIn('unknown', body['error'])


class ColourRelay(unittest.TestCase):
    def test_worker_relays_frames_and_colour_without_computing(self):
        import backend.fusion_worker as fw
        from unittest.mock import patch
        seen, done = [], []

        class FakeFusion:
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            def add_frame(self, stream, entry, *, jpeg=None, rgb=None):
                seen.append(('frame', stream, entry['sim_t'], jpeg))
                return True

            def process(self, scan):
                seen.append(('scan', scan['stream']))
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=2, foreground=2, v_scan=0.2,
                            v_est=0.2, accumulated=2, proc_s=0.001, latency_s=0.0, colour=dict(coloured=1))

            def coloured_cart_cloud(self):
                rows = np.array([[0.0, 0, 0, 0], [0.01, 0, 0, 0]])
                return rows, dict(rgb=np.array([[1, 2, 3], [0, 0, 0]], np.uint8), coloured=np.array([True, False]),
                                  range_m=np.array([0.5, np.nan]), count=np.array([1, 0]),
                                  summary=dict(voxels=2, coloured=1, coverage=0.5, cameras=['rgb_top']))

        cfg = load_config().as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        acq = dict(generation='g', epoch=1)
        with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
            w = fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None, cloud_every_scans=1,
                                cloud_max_points=10, on_result=lambda r, c, a: done.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq)
            w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.05), jpeg=b'J'), acq)
            w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.06), jpeg=b'old'), dict(generation='g', epoch=0))
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
            for _ in range(200):
                if done:
                    break
                import time
                time.sleep(0.01)
        self.assertEqual(seen, [('frame', 'rgb_top', 0.05, b'J'), ('scan', 'lidar_left')])   # obsolete frame dropped
        result, cloud_payload, a = done[0]
        self.assertEqual((result['colour'], a), (dict(coloured=1), acq))
        self.assertEqual(base64.b64decode(cloud_payload['rgb_b64']), bytes([1, 2, 3, 0, 0, 0]))
        self.assertEqual(base64.b64decode(cloud_payload['coloured_b64']), bytes([1, 0]))
        self.assertEqual(cloud_payload['colour']['coverage'], 0.5)


    def test_colour_cloud_failure_still_emits_the_geometry_cloud(self):
        import backend.fusion_worker as fw
        cfg = load_config(environ={}).as_dict()
        fusion_cfg = dict(cfg['fusion'], rgb_colour=dict(cfg['fusion']['rgb_colour'], decode_threads=0))
        portal = dict(cart=dict(width_y=cfg['portal']['cart']['width_y'], height=cfg['portal']['cart']['height']),
                      envelope=cfg['portal']['envelope'])
        done = []

        class FailingColourCloudFusion:
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            def process(self, sc):
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=2, foreground=2, v_scan=0.25,
                            v_est=0.25, displacement=0.05, bbox_portal=dict(frame='portal', length_m=0.75),
                            accumulated=2, proc_s=0.001, latency_s=0.0,
                            colour=dict(available=False, error='RuntimeError: scan colour boom'))

            def cart_cloud(self):
                return np.array([[0.0, 0.0, 0.1, 0.0], [0.5, 0.2, 0.2, 0.0]])

            def coloured_cart_cloud(self):
                raise RuntimeError('cloud colour boom')

            def cart_dimensions(self, c):
                return dict(length_m=0.5, width_m=0.2, height_m=0.1)

            def cart_bbox_portal(self, *, t, v_scan=None):
                return dict(frame='portal', length_m=0.5, t=t, v_scan=v_scan)

        acq = dict(generation='g', epoch=1)
        with (self.assertLogs('backend.fusion_worker', level='WARNING'),
              patch.object(fw, 'OnlineLidarFusion', FailingColourCloudFusion)):
            w = fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(fusion_cfg), portal, None, cloud_every_scans=1,
                                cloud_max_points=10, on_result=lambda r, c, a: done.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'lidar_left': 1}), acq)
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
            for _ in range(200):
                if done:
                    break
                time.sleep(0.01)
        self.assertEqual(len(done), 1)
        r_out, c_out, _ = done[0]
        self.assertEqual(r_out['v_est'], 0.25)
        self.assertIsNotNone(r_out['bbox_portal'])
        self.assertFalse(r_out['colour']['available'])
        self.assertIsNotNone(c_out)
        self.assertEqual(c_out['dimensions']['length_m'], 0.5)
        self.assertFalse(c_out['colour']['available'])


class UnrecordedPreviewFrames(unittest.TestCase):
    """A viewer-only preview (`recorded: False`) must never reach fusion.

    The gantry cameras keep streaming to the browser while the recording is sealed or the cart is
    outside its window ([USER 2026-12-20]). Those frames have no PNG beside them, no manifest entry and
    no sequence number, so fusion must not decode them or colour cart voxels from them -- during a
    dispatch they show a bay the cart has already left.
    """

    def _worker(self, seen: list) -> tuple:
        """A worker whose fusion records what it was handed, and the acquisition it is running."""
        import backend.fusion_worker as fw

        class FakeFusion:
            pending_colour = 0

            def __init__(self, *a, **k):
                pass

            def add_frame(self, stream, entry, *, jpeg=None, rgb=None):
                seen.append((stream, entry.get('sim_t')))
                return True

            def close(self):
                pass

        cfg = load_config().as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        patcher = patch.object(fw, 'OnlineLidarFusion', FakeFusion)
        patcher.start()
        self.addCleanup(patcher.stop)
        w = fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None,
                            cloud_every_scans=1, cloud_max_points=10, on_result=lambda r, c, a: None)
        self.addCleanup(w.close)
        acq = dict(generation='g', epoch=1)
        w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq)
        wait_until(lambda: w.fusion is not None)       # the meta is processed on the worker thread
        return w, acq

    def test_preview_frames_never_enter_fusion_and_recorded_ones_do(self):
        seen: list = []
        w, acq = self._worker(seen)
        # Two previews (one RGB, one thermal) around one real sample.
        w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.01, recorded=False, sealed=True), jpeg=b'P'), acq)
        w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.02), jpeg=b'J'), acq)
        w.submit_frame(dict(entry=dict(stream='thermal_left', sim_t=0.03, recorded=False), jpeg=b'P'), acq)
        wait_until(lambda: len(seen) >= 1 and w.backlog() == 0)
        time.sleep(0.05)                       # a dropped frame would arrive late, not never: give it the chance
        self.assertEqual(seen, [('rgb_top', 0.02)], 'only the recorded frame may reach fusion')
        self.assertEqual(w.previews_dropped, 2)

    def test_a_preview_costs_no_queue_slot(self):
        """Dropped at submit_frame, not inside the worker: no queue slot and no JPEG decode."""
        seen: list = []
        w, acq = self._worker(seen)
        wait_until(lambda: w.backlog() == 0)
        for _ in range(50):
            w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.01, recorded=False), jpeg=b'P'), acq)
        self.assertEqual(w.backlog(), 0)
        self.assertEqual(w.previews_dropped, 50)

    def test_only_an_explicit_false_is_dropped(self):
        """`recorded` absent means a recorded frame: every pass before this flag existed omitted it."""
        seen: list = []
        w, acq = self._worker(seen)
        w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.04, recorded=True), jpeg=b'J'), acq)
        w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.05), jpeg=b'J'), acq)
        wait_until(lambda: len(seen) >= 2)
        self.assertEqual(seen, [('rgb_top', 0.04), ('rgb_top', 0.05)])
        self.assertEqual(w.previews_dropped, 0)

    def test_the_gateway_reports_previews_dropped(self):
        """The L2 acceptance of 2026-12-20 had to prove that the sealed gantry's viewer-only frames were
        intercepted, and could not: the counter existed but Gateway.stats() did not carry it, so no
        /api/snapshot or `health` event ever showed it. It does now."""
        from backend.app import Gateway
        seen: list = []
        w, acq = self._worker(seen)
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.fusion = w
        self.assertEqual(g.stats()['fusion']['previews_dropped'], 0)
        w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.01, recorded=False, sealed=True), jpeg=b'P'), acq)
        w.submit_frame(dict(entry=dict(stream='thermal_left', sim_t=0.02, recorded=False), jpeg=b'P'), acq)
        self.assertEqual(g.stats()['fusion']['previews_dropped'], 2,
                         'the interception must be readable without opening the process')

    def test_a_gateway_without_fusion_still_reports(self):
        """stats() keeps `fusion: None` when fusion is off; the new key must not change that."""
        from backend.app import Gateway
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        self.assertIsNone(g.stats()['fusion'])


class AlertRelay(unittest.TestCase):
    def test_worker_relays_the_fusion_alert_unchanged(self):
        """The Alert of a result is the one fusion produced; a result without one carries None. Nothing is decided here."""
        import backend.fusion_worker as fw
        alert = dict(pass_id='p', cart_id='p/0', timestamp=0.1,
                     defects=[dict(type='bearing_overheat', component='bearing', location='axle_1_left', score=0.8,
                                   evidence=['lidar_left', 'thermal_left'])])
        as_produced = repr(alert)
        produced, done = [alert, None], []

        class FakeFusion:
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            def process(self, sc):
                r = dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=2, foreground=2, v_scan=0.2, v_est=0.2,
                         accumulated=2, proc_s=0.001, latency_s=0.0)
                a = produced.pop(0)
                if a is not None:
                    r['alert'] = a
                return r

            def cart_cloud(self):
                return np.zeros((0, 4))

            def drain_colour(self):
                return False

        cfg = load_config(environ={}).as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        acq = dict(generation='g', epoch=1)
        with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
            w = fw.FusionWorker(cfg['sensors']['lidar'], _with_segmentation_off(cfg['fusion']), portal, None, cloud_every_scans=1,
                                cloud_max_points=10, on_result=lambda r, c, a: done.append(r))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq)
            for _ in range(2):
                w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
            self.assertTrue(wait_until(lambda: len(done) == 2))
        self.assertIs(done[0]['alert'], alert)
        self.assertEqual(repr(done[0]['alert']), as_produced)
        self.assertIsNone(done[1]['alert'])


class LateThermal(unittest.TestCase):
    """Thermal frames that arrive after the last scan still reach the inspection, as an updated result."""

    def test_the_last_result_is_sent_again_when_late_thermal_changes_it(self):
        import backend.fusion_worker as fw
        published, state = [], dict(waiting=1, with_frame=0, frames=0)

        class FakeFusion:
            source_names = ['lidar_left']

            def __init__(self, *a, **k):
                pass

            def thermal_alignment(self):
                return {'thermal_left': dict(scans=1, with_frame=state['with_frame'], waiting=state['waiting'],
                                             newest_t=None)}

            @property
            def pending_thermal(self):
                return state['waiting']

            def process(self, scan):
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=1, foreground=1, v_scan=0.2,
                            v_est=0.2, accumulated=1, proc_s=0.001, latency_s=0.0, alert=dict(defects=[]),
                            thermal_alignment=self.thermal_alignment())

            def add_frame(self, stream, entry, **kw):
                state['frames'] += 1
                if entry['hit']:
                    state['ready'] = True
                else:
                    state['waiting'] = 0                       # the camera has passed the scan: nothing to map

            def drain_thermal(self):
                if not state.pop('ready', False):
                    return 0
                state.update(waiting=0, with_frame=1)
                return 5

            def late_update(self, t):
                return dict(alert=dict(defects=['hot'] if state['with_frame'] else []), alert_diagnostics=None,
                            thermal_hotspots=[], thermal_alignment=self.thermal_alignment())

            def cart_cloud(self):
                return np.zeros((0, 4))

        cfg = load_config(environ={}).as_dict()
        acq = dict(generation='g', epoch=1)
        for hit, defects in ((True, ['hot']), (False, [])):
            published.clear()
            state.update(waiting=1, with_frame=0)
            with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
                w = fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], cfg['portal'], None, cloud_every_scans=100,
                                    cloud_max_points=10, on_result=lambda r, c, a: published.append((r, c, a)))
                self.addCleanup(w.close)
                w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq)
                w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
                self.assertTrue(wait_until(lambda: len(published) == 1))
                w.submit_frame(dict(entry=dict(stream='thermal_left', hit=hit)), acq)
                self.assertTrue(wait_until(lambda: len(published) == 2), f'hit={hit}')
                time.sleep(0.2)
            result, _, got = published[1]
            self.assertEqual(len(published), 2, 'sent once, not on every poll')
            self.assertEqual((result['alert']['defects'], result['t_end'], got), (defects, 0.1, acq))
            self.assertEqual(result['thermal_alignment']['thermal_left']['waiting'], 0)
            self.assertEqual(w.errors, 0)


class ThermalLayerRelay(unittest.TestCase):
    """What the worker sends is fusion's thermal layer, strided to the display cloud and nothing else.

    `fusion/thermal/mapping.py` cloud_thermal() returns both the encoded `layer` and the arrays it was
    built from. Commit 4.1 (2026-12-20) strides the arrays; before it, the worker decoded the layer's
    base64 back into those same arrays first. The result is the same bytes, which the second test pins.
    """

    N = 10

    def fake(self, rows, *, arrays=True):
        n = len(rows)
        temp = np.arange(n, dtype=np.float32)
        p90, observed, observations = temp + 1, np.ones(n, bool), np.full(n, 3)
        layer = th.encode_thermal_layer(temp, p90, observed, observations, range_c=[0, float(n - 1)],
                                        hotspots=[], streams=['thermal_left'])
        payload = dict(layer=layer, summary={})
        if arrays:
            payload.update(temperature=temp, p90=p90, observed=observed, observations=observations)

        class Fake:
            thermal_cameras = ['thermal_left']

            def thermal_cart_cloud(self):
                return rows, payload
        return Fake(), temp

    def worker(self, fusion):
        from backend.fusion_worker import FusionWorker
        w = FusionWorker.__new__(FusionWorker)
        w.fusion = fusion
        return w

    def rows(self, n):
        return np.c_[np.arange(n * 3, dtype=np.float32).reshape(n, 3), np.zeros(n, np.float32)]

    def test_layer_is_strided_like_the_cloud(self):
        rows = self.rows(self.N)
        fusion, temp = self.fake(rows)
        worker = self.worker(fusion)
        out = worker._thermal_layer(rows, 3)
        th.validate_thermal_layer(out, len(rows[::3]))
        np.testing.assert_array_equal(th.decode_thermal_layer(out)['temperature'], temp[::3])
        bad = worker._thermal_layer(rows[:5], 1)                                # rows differ: reported, cloud kept
        self.assertFalse(bad['available'])

    def test_the_relayed_layer_is_what_decoding_fusions_own_layer_would_have_given(self):
        """The equivalence Commit 4.1 rests on, at every stride the display budget can choose."""
        rows = self.rows(self.N)
        fusion, _ = self.fake(rows)
        src = fusion.thermal_cart_cloud()[1]['layer']
        a = th.decode_thermal_layer(src)
        for k in (1, 2, 3, 5, 7, self.N, self.N + 4):
            with self.subTest(stride=k):
                was = th.encode_thermal_layer(a['temperature'][::k], a['p90'][::k], a['observed'][::k],
                                              a['observations'][::k], range_c=src['range_c'],
                                              hotspots=src['hotspots'], streams=src['streams'])
                out = dict(self.worker(fusion)._thermal_layer(rows, k))
                out.pop('summary', None)
                self.assertEqual(out, was)

    def test_a_layer_without_fusions_arrays_is_reported_not_guessed(self):
        """A thermal payload missing them is a fusion-side fault; the geometry cloud still goes out."""
        rows = self.rows(self.N)
        fusion, _ = self.fake(rows, arrays=False)
        out = self.worker(fusion)._thermal_layer(rows, 2)
        self.assertFalse(out['available'])
        self.assertIn('KeyError', out['error'])
