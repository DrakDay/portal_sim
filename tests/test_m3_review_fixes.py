"""M3 independent review round 1 (2026-12-14): deterministic regression tests for the fixes."""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from portal_core.config import load_config  # noqa: E402
from portal_core.sensors.image_stream import FrameSchedule  # noqa: E402
from sim.acquisition.plan import PassPlan  # noqa: E402


def stamps(n_updates: int, dt: float, every: int, phase: int, quant: str, latency_s: float):
    """Delivered reference times on the timeline grid, quantized to integer ns, shifted by a float latency."""
    out = []
    for k in range(phase, n_updates, every):
        t = k * dt
        # Replicator reference times seen 2026-12-14: up to 2 ns below the exact grid time (review M3 round 1)
        ns = dict(floor=math.floor(t * 1e9), round=round(t * 1e9), early=math.floor(t * 1e9) - 1,
                  late=math.ceil(t * 1e9) + 1)[quant]
        out.append(ns / 1e9 - latency_s)
    return out


class MultiTickSlots(unittest.TestCase):
    """MAJOR 2: a frame on a 30 Hz slot boundary arriving a few ns early must not fall into the previous slot."""

    def setUp(self):
        cfg = load_config(environ={}).as_dict()
        self.plan = PassPlan.from_config(cfg['capture'])
        self.sensors = cfg['sensors']

    def run_schedule(self, fps, every, phase, quant, latency_updates):
        dt = self.plan.dt
        s = FrameSchedule(*self.plan.window, fps, step=dt)
        seqs = [q for t in stamps(self.plan.n_updates + 10, dt, every, phase, quant, latency_updates * dt)
                if (q := s.select(t)) is not None]
        return s, seqs

    def test_thermal_30hz_keeps_every_slot(self):
        fps = float(self.sensors['thermal']['fps'])
        every = round(self.plan.updates_hz / fps)
        for phase in range(every):
            for quant in ('floor', 'round', 'early', 'late'):
                for lat in (0, 1, 2, 3):
                    s, seqs = self.run_schedule(fps, every, phase, quant, lat)
                    with self.subTest(phase=phase, quant=quant, latency=lat):
                        self.assertEqual(len(seqs), s.expected)
                        self.assertEqual(seqs, list(range(1, s.expected + 1)))     # contiguous, nothing same_slot
        self.assertEqual(s.expected, 201)                                          # 6.7 s window at 30 Hz

    def test_rgb_counts_unchanged(self):
        for profile in ('dataset', 'live'):
            fps = float(self.sensors['rgb']['profiles'][profile]['fps'])
            for quant in ('floor', 'round', 'early', 'late'):
                for lat in (0, 2):
                    s, seqs = self.run_schedule(fps, 1, 0, quant, lat)
                    with self.subTest(profile=profile, quant=quant, latency=lat):
                        self.assertEqual(len(seqs), s.expected)
                        self.assertEqual(s.expected, 154)                          # recorded passes: 154 per camera



def preview_meta(fps=30.0, rate=15.0):
    """Meta as the live channel / gateway replay publish it (production shape: sim.preview_streams)."""
    from portal_core.sensors.thermal import preview_streams
    devices = {s: dict(kind='thermal', profile=dict(fps=fps, preview=dict(rate_hz=rate)), effective=dict(fps=fps))
               for s in ('thermal_left', 'thermal_right')}
    return dict(pass_id='p', devices=devices, streams=preview_streams(devices))


class PreviewCadence(unittest.TestCase):
    def test_meta_publishes_the_delivered_rate(self):
        m = preview_meta()
        self.assertEqual(m['streams']['thermal_left'], dict(kind='thermal', preview_hz=15.0))

    def test_fusion_maps_every_scan_at_preview_cadence(self):
        """MAJOR 1: 15 Hz preview frames vs 10 Hz scans whose mean time sits 17.2 ms from the nearest frame."""
        import numpy as np
        from test_thermal_fusion import _make_mapper, _thermal_entry, down_camera
        cam = down_camera([0.0, 0.0, 2.0])
        def mapped(meta_streams):
            mapper = _make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1),
                                  proj_over=dict(image_margin_px=0, occlusion=False), manifest_extra=meta_streams)
            # acquisition order: preview frames (seq 2, 4, ... at 15 Hz) and scans whose mean time is 17.2 ms from the
            # nearest frame (pass_0010: 16.5-16.8 ms, within 0.5 ms of the 30 Hz tolerance; drift pushes it past)
            items = [(seq / 30, 'frame', seq) for seq in range(2, 40, 2)]
            # a scan is delivered at its end, half a 10 Hz period after its mean point time
            items += [(0.1 + i * 0.1 + 0.0172 + 0.05, 'scan', 0.1 + i * 0.1 + 0.0172) for i in range(10)]
            out = []
            for t, kind, seq in sorted(items):
                if kind == 'scan':
                    t = seq
                if kind == 'frame':
                    mapper.add_frame('thermal_left', _thermal_entry('thermal_left', t, seq, width=64, height=48),
                                     temp_c=np.full((48, 64), 30.0, np.float32))
                else:
                    r = mapper.map_scan('lidar_left', np.array([[0.0, 0.0, 0.0]]), np.array([t]), np.array([0.0]), 0.0,
                                        np.zeros((0, 3)))
                    out.append(r['mapped'])
            return out
        thirty = dict(devices={'thermal_left': dict(kind='thermal', effective=dict(fps=30.0))})
        preview = dict(thirty, streams={'thermal_left': dict(kind='thermal', preview_hz=15.0)})
        self.assertTrue(all(mapped(preview)))                           # every scan mapped at the delivered cadence
        self.assertFalse(all(mapped(thirty)))                           # the 30 Hz tolerance loses some (old behaviour)

    def test_gateway_health_counts_preview_stride(self):
        """MAJOR 3: preview seq 2, 4, ... is complete; a real gap is still counted."""
        from gateway.state import GatewayState
        from portal_core.config import load_config
        st = GatewayState('live', [], viewer_cfg=load_config(environ={}).viewer)
        st.on_meta(preview_meta(), dict(generation='g', epoch=1))
        dev = st.devices['thermal_left']
        self.assertAlmostEqual(dev.nominal_period_s, 1 / 15)
        for seq in range(2, 22, 2):
            dev.sample(sim_t=seq / 30, wall=float(seq), latency_s=0.0, seq=seq)
        self.assertEqual((dev.received, dev.missing), (10, 0))
        dev.sample(sim_t=26 / 30, wall=26.0, latency_s=0.0, seq=26)    # seq 22, 24 not delivered -> 2 missing
        self.assertEqual(dev.missing, 2)


class WriterAndReader(unittest.TestCase):
    def test_failed_thermal_png_is_not_indexed(self):
        """MINOR 4: the frame index never lists a PNG that was not written."""
        import tempfile
        import numpy as np
        from unittest.mock import patch
        from portal_core import RunWriter
        from portal_core.sensors import thermal as th
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            e = dict(generation='g', epoch=1, pass_id=w.pass_id, stream='thermal_left', instrument=True, kind='thermal',
                     seq=1, sim_t=1.0, raw_sim_t=1.0, reference_time={}, encoding='png16_kelvin', kelvin_per_lsb=0.01)
            raw = th.celsius_to_raw(np.full((4, 6), 20.0), 0.01)
            with patch('portal_core.sensors.thermal.encode_png16', side_effect=OSError('disk full')):
                with self.assertRaises(OSError):
                    w.write_thermal_frame('thermal_left', raw, e)
            self.assertEqual(w.frame_index.get('thermal_left'), [])
            w.write_thermal_frame('thermal_left', raw, dict(e, seq=2, sim_t=1.1))
            self.assertEqual([f['seq'] for f in w.frame_index['thermal_left']], [2])

    def test_rgb_readers_reject_thermal_streams(self):
        """MINOR 7."""
        import tempfile
        from test_m3_integration import thermal_run
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            entry = run.frames('thermal_left')[0]
            with self.assertRaises(ValueError):
                run.load_rgb('thermal_left', entry)
            with self.assertRaises(ValueError):
                run.frame_jpeg('thermal_left', entry)
            self.assertEqual(run.load_thermal_c('thermal_left', entry).shape, (48, 64))


if __name__ == '__main__':
    unittest.main()
