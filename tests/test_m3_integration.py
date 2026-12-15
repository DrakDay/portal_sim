"""M3 T3 wiring (no Isaac): thermal on the live channel format, gateway replay, fusion feeding and thermal layer relay."""
import importlib.util
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from portal_core import LIDAR_DTYPE, Run, RunWriter  # noqa: E402
from portal_core import thermal as th  # noqa: E402

PREVIEW = dict(rate_hz=15.0, range_c=[0.0, 100.0], palette='iron', jpeg_quality=80, grid=[16, 12])
STOPS = [[0.0, 0, 0, 10], [0.5, 184, 36, 107], [1.0, 255, 253, 232]]


def wait_until(cond, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.01)
    return False


def thermal_run(tmp: str, n: int = 6) -> Run:
    """Recorded pass with one thermal stream at 30 Hz (64 x 48) and one LiDAR scan."""
    w = RunWriter(Path(tmp))
    for k in range(n):
        t = 1.0 + k / 30
        entry = dict(generation='g', epoch=1, pass_id=w.pass_id, stream='thermal_left', instrument=True, kind='thermal',
                     seq=k + 1, sim_t=t, raw_sim_t=t, reference_time=dict(referenceTimeNumerator=0, referenceTimeDenominator=1),
                     encoding='png16_kelvin', kelvin_per_lsb=0.01)
        w.write_thermal_frame('thermal_left', th.celsius_to_raw(np.full((48, 64), 20.0 + k), 0.01), entry)
    pts = np.zeros(3, dtype=LIDAR_DTYPE)
    w.write_lidar_scan('lidar_left', pts, 1.0, 1.1, {})
    w.finish(dict(streams={'thermal_left': dict(kind='thermal', instrument=True, directory='thermal_left',
                                                encoding='png16_kelvin', unit='K', kelvin_per_lsb=0.01),
                           'lidar_left': dict(kind='lidar')},
                  devices={'thermal_left': dict(kind='thermal', profile=dict(fps=30.0, preview=PREVIEW, palettes=dict(iron=STOPS)),
                                            effective=dict(fps=30.0))},
                  calibration={'thermal_left': dict(instrument=True, frame_id='thermal_left')}))
    return Run(w.dir)


class LiveFrame(unittest.TestCase):
    def test_live_entry_follows_the_contract(self):
        entry = dict(generation='g', epoch=1, pass_id='p', stream='thermal_left', instrument=True, kind='thermal', seq=2,
                     sim_t=1.0, raw_sim_t=1.0, reference_time={}, width=64, height=48, encoding='png16_kelvin',
                     kelvin_per_lsb=0.01, file='x.png')
        t_c = np.linspace(10, 90, 64 * 48).reshape(48, 64)
        live, jpeg = th.live_frame(entry, t_c, dict(frame_id='thermal_left'), PREVIEW, 123.0, STOPS)
        th.validate_frame_entry(live, live=True)
        self.assertEqual(jpeg[:2], b'\xff\xd8')
        self.assertEqual(th.decode_grid(live['radiometric']).shape, (12, 16))
        self.assertEqual(live['jpeg_bytes'], len(jpeg))


class GatewayReplayThermal(unittest.TestCase):
    def test_thermal_frames_at_preview_rate_in_live_format(self):
        from gateway.sources import ReplaySource
        from portal_core.live_control import COMPLETED
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertTrue(src.control('start', {}, 'r1')['ok'])
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            frames = [m for m in msgs if m['type'] == 'frame']
            self.assertEqual([m['entry']['seq'] for m in frames], [2, 4, 6])        # 30 Hz recorded -> 15 Hz preview
            for m in frames:
                th.validate_frame_entry(m['entry'], live=True)
                self.assertEqual(m['entry']['kind'], 'thermal')
                self.assertEqual(m['jpeg'][:2], b'\xff\xd8')
            grid = th.decode_grid(frames[0]['entry']['radiometric'])
            np.testing.assert_allclose(grid, 21.0, atol=0.05)                    # seq 2 = 21 deg C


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


class ThermalLayerRelay(unittest.TestCase):
    def test_layer_is_strided_like_the_cloud(self):
        from gateway.fusion_worker import FusionWorker
        n = 10
        rows = np.c_[np.arange(n * 3, dtype=np.float32).reshape(n, 3), np.zeros(n, np.float32)]
        temp = np.arange(n, dtype=np.float32)
        layer = th.encode_thermal_layer(temp, temp + 1, np.ones(n, bool), np.full(n, 3), range_c=[0, 9], hotspots=[],
                                        streams=['thermal_left'])

        class Fake:
            thermal_cameras = ['thermal_left']

            def thermal_cart_cloud(self):
                return rows, dict(layer=layer, summary={})
        worker = FusionWorker.__new__(FusionWorker)
        worker.fusion = Fake()
        out = worker._thermal_layer(rows, 3)
        th.validate_thermal_layer(out, len(rows[::3]))
        np.testing.assert_array_equal(th.decode_thermal_layer(out)['temperature'], temp[::3])
        bad = worker._thermal_layer(rows[:5], 1)                                # rows differ: reported, cloud kept
        self.assertFalse(bad['available'])


if __name__ == '__main__':
    unittest.main()
