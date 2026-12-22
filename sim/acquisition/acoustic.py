"""Acoustic arrays of one pass: blocks of synthesised microphone pressure, recorded and published. No Isaac imports.

The sound does not come from the renderer: it is computed from the planned cart motion and the arrays' mounted poses
(synth/acoustic.py). The loop only says how far simulated time has come (`advance`); every block that is complete by
then is synthesised on one worker thread, written, and published. The queue is bounded and the loop waits when it is
full, so a block is never dropped here. The arrays record the cart's pass window and nothing after it: the parked cart
is silent, and what follows is the robot's to record.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from portal_core import profiling
from portal_core.sensors.acoustic import KIND, UNIT, block_entry, delivered_rate_hz, microphones_m, to_portal
from synth.acoustic import MODEL, MODEL_VERSION, AcousticSynthesizer, SoundField, cart_sources

logger = logging.getLogger(__name__)
TRUTH_STEP_S = 0.01                    # truth/sound_sources.npz: source positions this often


class AcousticCapture:
    def __init__(self, cfg: dict, plan, sensor_to_portal):
        """plan: sim.acquisition.plan.PassPlan. sensor_to_portal(instrument id) -> 4x4 mounted pose."""
        self.cfg, self.plan, self.ac = cfg, plan, cfg['sensors']['acoustic']
        self.rate = delivered_rate_hz(self.ac)
        self.n = round(float(self.ac['block_s']) * self.rate)
        self.block_s = self.n / self.rate
        self.blocks = math.floor((plan.window[1] - plan.window[0]) / self.block_s + 1e-6)
        self.channels = {i['id']: dict(frame_id=i['frame'], T=np.asarray(sensor_to_portal(i['id']), np.float64))
                         for i in cfg['sensors']['instances'] if i['type'] == KIND}
        self.pool: ThreadPoolExecutor | None = None
        self.accepting = False
        self.failure: BaseException | None = None
        self.writer = None

    def metadata(self, devices: dict, calibration: dict) -> None:
        """Observation metadata (manifest and live meta): what the arrays are, never what they will hear."""
        ac = self.ac
        for stream, ch in self.channels.items():
            devices[stream] = dict(
                kind=KIND, model=ac['model'],
                effective=dict(array_geometry=dict(ac['array_geometry']), channels=ac['channels'],
                               sample_rate_hz=ac['sample_rate_hz'], delivered_rate_hz=self.rate, block_s=self.block_s),
                synthesis=dict(model=MODEL, model_version=MODEL_VERSION, synthetic=True))
            calibration[stream] = dict(frame_id=ch['frame_id'], sensor_to_portal=ch['T'].tolist(),
                                       source='USD world transform of the simulated sensor prim (ideal mount)')

    # ---- one pass --------------------------------------------------------------------------------------------------
    def start(self, writer, *, generation: str, epoch: int, sound_defects=(), publisher=None, pass_id=None) -> None:
        """writer: RunWriter, or None when the pass is not saved (it is still synthesised and published)."""
        self.writer, self.publisher = writer, publisher
        self.identity = dict(generation=generation, epoch=epoch, pass_id=writer.pass_id if writer is not None else pass_id)
        self.sound_defects = [dict(d) for d in sound_defects]
        self.sources = cart_sources(self.cfg['sounds'], self.cfg['cart_model'], self.sound_defects) \
            if self.plan.cart_present else []
        self.next, self.failure, self.futures, self.synths = 0, None, [], None
        self.kept = dict.fromkeys(self.channels, 0)
        self.time_s = dict(synth=0.0, wait=0.0)
        self.slots = threading.BoundedSemaphore(int(self.cfg['capture']['acoustic_io']['max_pending_blocks']))
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='acoustic-synth')
        self.accepting = True

    def advance(self, sim_t: float) -> None:
        """Simulated time (s, pass clock) has reached sim_t: queue every block that is complete by now."""
        while self.accepting and self.next < self.blocks \
                and self.plan.window[0] + (self.next + 1) * self.block_s <= sim_t + 1e-6:
            for stream in self.channels:
                t0 = time.perf_counter()
                self.slots.acquire()                              # back-pressure: the loop waits, never drops
                self.time_s['wait'] += time.perf_counter() - t0
                future = self.pool.submit(self._block, stream, self.next)
                future.add_done_callback(lambda _f, s=self.slots: s.release())
                self.futures.append(future)
            self.next += 1

    def _synthesizers(self) -> dict:
        field = SoundField(self.sources, cart_x=self.plan.cart_x_array,
                           wheel_radius_m=self.cfg['cart_model']['wheel']['tread_radius'], window=self.plan.window,
                           rate_hz=self.ac['sample_rate_hz'],
                           speed_of_sound_mps=self.cfg['sounds']['speed_of_sound_mps'], seed=self.cfg['runtime']['seed'])
        mics = microphones_m(self.ac['array_geometry'])
        return {s: AcousticSynthesizer(field, to_portal(mics, ch['T']), stream=s, seed=self.cfg['runtime']['seed'],
                                       background=self.cfg['sounds']['background'], rate_hz=self.rate)
                for s, ch in self.channels.items()}

    def _block(self, stream: str, seq: int) -> None:
        """Worker thread, one block at a time and in order."""
        if self.failure is not None:
            return
        try:
            t0 = time.perf_counter()
            with profiling.get().span('acoustic.synth', cat='sim', stream=stream):
                if self.synths is None:
                    self.synths = self._synthesizers()
                t_start = self.plan.window[0] + seq * self.block_s
                samples = self.synths[stream].block(seq, t_start, self.n)
            self.time_s['synth'] += time.perf_counter() - t0
            entry = block_entry(seq, t_start, samples, self.rate)
            if self.writer is not None:
                self.writer.write_audio_block(stream, samples, entry, total_samples=self.blocks * self.n)
            if self.publisher is not None:
                self.publisher.publish_audio(stream, dict(entry, **self.identity), samples)
            self.kept[stream] += 1
        except BaseException as exc:  # noqa: BLE001 - surfaced by check() on the simulation loop
            self.failure = exc
            logger.exception('acoustic %s: block %d failed', stream, seq)

    def check(self) -> None:
        if self.failure is not None:
            raise RuntimeError(f'acoustic capture failed: {self.failure}') from self.failure

    def stop(self) -> None:
        """No new blocks; every queued one synthesised, written and published. Idempotent."""
        self.accepting = False
        if self.pool is not None:
            self.pool.shutdown(wait=True)
            self.pool = None

    def finish(self, streams: dict, diagnostics: dict) -> list[str]:
        """Close the waveforms and describe them in the manifest; returns the errors of the pass."""
        self.stop()
        errors = [] if self.failure is None else [f'acoustic capture failed: {type(self.failure).__name__}: {self.failure}']
        mics = microphones_m(self.ac['array_geometry'])
        for stream, ch in self.channels.items():
            diagnostics[stream] = dict(blocks_expected=self.blocks, blocks_kept=self.kept[stream],
                                       blocks_missing=self.blocks - self.kept[stream])
            if self.writer is None or not self.kept[stream]:
                continue
            meta = dict(unit=UNIT, dtype='float32', layout='channels x samples', sample_rate_hz=self.rate,
                        converter_rate_hz=self.ac['sample_rate_hz'], t_start=self.plan.window[0], time='pass clock, s',
                        microphones_sensor_m=mics.round(6).tolist(),
                        microphones_portal_m=to_portal(mics, ch['T']).round(6).tolist(),
                        synthesis=dict(model=MODEL, model_version=MODEL_VERSION, synthetic=True))
            info = self.writer.finish_audio(stream, meta)
            streams[stream] = dict(kind=KIND, instrument=True, directory=stream, sample_rate_hz=self.rate,
                                   channels=self.ac['channels'], unit=UNIT, **info)
        if self.writer is not None:
            self._write_truth()
        blocks = max(sum(self.kept.values()), 1)
        self.loop_timing = dict(synth_ms_per_block=round(self.time_s['synth'] * 1e3 / blocks, 2),
                                backpressure_wait_s=round(self.time_s['wait'], 3))
        return errors

    def _write_truth(self) -> None:
        t = np.arange(self.plan.window[0], self.plan.window[1] + TRUTH_STEP_S / 2, TRUTH_STEP_S)
        x = self.plan.cart_x_array(t)
        self.writer.write_sound_truth(
            dict(model=MODEL, model_version=MODEL_VERSION, sound_defects=self.sound_defects, sounds=self.cfg['sounds'],
                 sources=[dict(name=s.name, kind=s.kind, xyz_cart_m=list(s.xyz_m), level_db_1m=s.level_db,
                               band_hz=list(s.band_hz), modulation=s.modulation) for s in self.sources]),
            dict(t=t, names=np.array([f'{s.name}:{s.kind}' for s in self.sources]),
                 xyz_portal_m=np.array([np.column_stack([x + s.xyz_m[0], np.full((len(t), 2), s.xyz_m[1:])])
                                        for s in self.sources]).reshape(len(self.sources), len(t), 3)))

    def close(self) -> None:
        try:
            self.stop()
        except Exception:  # noqa: BLE001 - teardown must go on
            logger.exception('acoustic: stopping the worker failed')
