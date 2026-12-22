"""Replaying a recorded pass: the merged stream iterator, and running fusion over it in this process.

Two near-identical time-merging iterators existed before the 2026-12-20 split: Run.iter_scans (LiDAR only) and
tools/run_fusion.py's iter_scans_and_frames (LiDAR + RGB + thermal). Both sorted their items by acquisition
time, both paced by the same `wall0 + (t - t0) / rate` formula, and both had to agree with the gateway replay
for a replay to mean anything. iter_replay below is that one iterator; Run.iter_scans delegates to it.

Only the merging and pacing live here: portal_core is below fusion in the layer graph
(tests/architecture/test_layer_dependencies.py), so driving an OnlineLidarFusion over these items and writing
its output belongs in fusion/replay.py, which imports this module.
"""
from __future__ import annotations

import time
from typing import Iterator

MODALITY_SCAN = 1
MODALITY_FRAME = 0
MODALITY_AUDIO = -1                 # a block is complete at its end, like a scan, and goes before a scan ending with it


def replay_items(run, *, feed_rgb: bool = True, feed_thermal: bool = True, feed_audio: bool = False) -> list[tuple]:
    """Every scan, frame and audio block of a pass as (t, modality, stream, entry), in the gateway's replay order.

    LiDAR scans and audio blocks are ordered by t_end (complete only at their end), frames by sim_t. The third and
    fourth tuple elements break ties deterministically, so two streams stamped identically always replay in
    the same order.
    """
    streams = []
    if feed_rgb:
        streams += list(run.rgb_streams)
    if feed_thermal:
        streams += list(run.thermal_streams)
    items = [(e['t_end'], MODALITY_SCAN, s, e) for s in run.lidar_streams for e in run.scans(s)]
    items += [(e['sim_t'], MODALITY_FRAME, s, e) for s in streams for e in run.frames(s)]
    if feed_audio:
        items += [(e['t_end'], MODALITY_AUDIO, s, e) for s in run.acoustic_streams for e in run.audio_blocks(s)]
    return sorted(items, key=lambda i: i[:3])


def pace(items: Iterator[tuple], rate: float | None):
    """Yield (item, published_wall), sleeping so item k is delivered at its simulation time divided by rate.

    rate None or 0: as fast as possible, and published_wall is simply now.
    """
    first = True
    wall0 = t0 = 0.0
    for item in items:
        t = item[0]
        if first:
            wall0, t0, first = time.time(), t, False
        if rate:
            delay = wall0 + (t - t0) / rate - time.time()
            if delay > 0:
                time.sleep(delay)
        now = time.time()
        yield item, (now if not rate else wall0 + (t - t0) / rate)


def iter_replay(run, rate: float | None = None, *, feed_rgb: bool = False, feed_thermal: bool = False,
                feed_audio: bool = False, lossless: bool = False):
    """Scans and frames of a recorded pass in acquisition order, shaped as fusion and the gateway expect them.

    A scan carries points, received_wall and published_wall, exactly like portal_core.live.LiveSource. A frame
    carries kind='frame' and either temp_c (thermal, full rate and resolution as degrees C), rgb (lossless
    recorded PNG) or jpeg (the display JPEG the gateway sends), which is what `lossless` selects.
    An audio block carries kind='audio' and samples (channels x samples, float32 Pa).
    """
    for (t, modality, stream, entry), published in pace(iter(replay_items(
            run, feed_rgb=feed_rgb, feed_thermal=feed_thermal, feed_audio=feed_audio)), rate):
        if modality == MODALITY_AUDIO:
            yield dict(kind='audio', stream=stream, entry=entry, samples=run.load_audio(stream, entry))
        elif modality == MODALITY_SCAN:
            yield dict(stream=stream, entry=entry, points=run.load_scan(stream, entry),
                       received_wall=time.time(), published_wall=published)
        elif stream in run.thermal_streams:
            yield dict(kind='frame', stream=stream, entry=dict(entry, camera=run.manifest['calibration'][stream]),
                       temp_c=run.load_thermal_c(stream, entry))
        elif lossless:
            yield dict(kind='frame', stream=stream, entry=entry, rgb=run.load_rgb(stream, entry))
        else:
            yield dict(kind='frame', stream=stream, entry=dict(entry, camera=run.manifest['calibration'][stream]),
                       jpeg=run.frame_jpeg(stream, entry))
