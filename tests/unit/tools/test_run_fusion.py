"""tools/run_fusion.py: what the replay and live entry feeds to fusion."""
from __future__ import annotations

import importlib.util
import io
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core.config import load_config
from tests.fixtures.repository import ROOT
from tests.fixtures.rgb_colouring import GREEN, down_camera, image
from tests.fixtures.thermal_stream import thermal_run
from tools.run_fusion import resolve_rgb_source


class RgbSource(unittest.TestCase):
    """Which RGB source a replay or a live run colours from."""

    def test_replay_source_comes_from_config_live_stays_jpeg(self):
        self.assertEqual(resolve_rgb_source(live=False, configured='png', override=None), 'png')
        self.assertEqual(resolve_rgb_source(live=False, configured='png', override='jpeg'), 'jpeg')
        self.assertEqual(resolve_rgb_source(live=False, configured='jpeg', override=None), 'jpeg')
        self.assertEqual(resolve_rgb_source(live=True, configured='png', override=None), 'live_jpeg')
        rc = load_config().as_dict()['fusion']['rgb_colour']
        for key in ('offline_source', 'lossless_sample_width_px', 'sampling', 'accumulation', 'accumulation_samples',
                    'trim_fraction'):
            self.assertIn(key, rc)


class ReplayFeedsThermal(unittest.TestCase):
    def test_run_fusion_feeds_recorded_thermal_frames_as_celsius(self):
        spec = importlib.util.spec_from_file_location('run_fusion_t', ROOT / 'tools' / 'run_fusion.py')
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            items = list(mod.iter_scans_and_frames(run, None, lossless=True, feed_rgb=False))
            frames = [i for i in items if i.get('kind') == 'frame']
            self.assertEqual(len(frames), 6)                                     # full rate offline
            self.assertEqual(frames[0]['temp_c'].shape, (48, 64))
            self.assertAlmostEqual(float(np.nanmean(frames[3]['temp_c'])), 23.0, places=2)
            self.assertIn('camera', frames[0]['entry'])
            self.assertEqual(sum(1 for i in items if i.get('kind') != 'frame'), 1)


class LiveFrames(unittest.TestCase):
    """A live run feeds the instrument RGB frames to fusion."""

    def test_live_mode_feeds_instrument_rgb_frames(self):
        import contextlib
        import sys
        import tempfile
        import threading
        from dataclasses import replace
        from unittest.mock import patch
        from PIL import Image
        from portal_core import LIDAR_DTYPE, LivePublisher
        from tools import run_fusion

        cfg_obj = load_config(environ={})
        settings = replace(cfg_obj.runtime.live, subscriber_poll_s=0.01, drain_timeout_s=2.0)
        pub = LivePublisher(settings.host, 0, 16, settings=settings)
        self.addCleanup(pub.close)
        port = pub.server.getsockname()[1]

        stream = 'lidar_left'
        cam = down_camera([0.0, 0.0, 2.0])
        manifest = dict(
            pass_id='pass_live_rgb',
            streams={stream: dict(kind='lidar'), 'rgb_top': dict(kind='rgb')},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'rgb_top': cam},
        )
        pub.set_meta(manifest, epoch=1, generation='gen-live-test')

        buf = io.BytesIO()
        Image.fromarray(image(GREEN)).save(buf, 'JPEG', quality=95)
        jpeg_bytes = buf.getvalue()

        rng = np.random.default_rng(11)
        xs = rng.uniform(-0.2, 0.2, 260)
        ys = rng.uniform(-0.2, 0.2, 260)
        zs = rng.uniform(0.05, 0.25, 260)

        def publish_stream():
            for _ in range(300):
                with pub.lock:
                    if pub.clients:
                        break
                import time
                time.sleep(0.01)
            # Presentation frame (instrument=False) must be ignored; instrument RGB frame must be fed.
            pub.publish_frame(dict(stream='presentation', instrument=False, sim_t=1.05,
                                   epoch=1, generation='gen-live-test'), jpeg_bytes)
            pub.publish_frame(dict(stream='rgb_top', instrument=True, sim_t=1.15, camera=cam,
                                   epoch=1, generation='gen-live-test'), jpeg_bytes)
            import time
            time.sleep(0.05)  # allow async JPEG decode to complete before burst of synthetic scans
            for i in range(4):
                t0 = 1.0 + i * 0.1
                pts = np.zeros(len(xs), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = xs + i * 0.025, ys, zs
                pts['ring'] = np.arange(len(xs)) % 64
                pts['t'] = t0 + np.linspace(0.0, 0.09, len(xs))
                pub.publish_scan(stream, dict(t_start=t0, t_end=t0 + 0.1), pts)
            pub.close()

        sender = threading.Thread(target=publish_stream, daemon=True)
        sender.start()
        with tempfile.TemporaryDirectory() as tmp:
            out_root = Path(tmp) / 'out'
            args = ['run_fusion.py', '--live', '--quiet', '--connect-timeout', '5', '--output-root', str(out_root)]
            with (patch.dict('os.environ', {'PORTAL_SIM_LIVE_PORT': str(port)}, clear=False),
                  patch.object(sys, 'argv', args), contextlib.redirect_stdout(io.StringIO())):
                run_fusion.main()
            sender.join(timeout=5.0)
            res_path = out_root / 'pass_live_rgb' / 'fusion_online_live' / 'results.json'
            data = json.loads(res_path.read_text(encoding='utf-8'))
            rc_sum = data['summary']['rgb_colour']
            self.assertEqual(rc_sum['frames_fed'], 1)
            self.assertEqual(rc_sum['source'], 'live_jpeg')
            self.assertGreater(rc_sum['coloured'], 0)
            self.assertGreater(rc_sum['coverage'], 0.0)
            self.assertTrue((out_root / 'pass_live_rgb' / 'fusion_online_live' / 'cart_cloud_rgb.npz').is_file())
        # --live --rgb-lossless must fail loudly instead of silently using JPEG.
        with (patch.object(sys, 'argv', ['run_fusion.py', '--live', '--rgb-lossless']),
              contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit)):
            run_fusion.main()
