"""One synthetic pass of the two acoustic arrays: the production capture, planned cart motion, nominal mounts."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from sim.acquisition.acoustic import AcousticCapture
from sim.acquisition.plan import PassPlan
from tests.fixtures.repository import CFG

SIDES = ('left', 'right')


def sound_defect(kind='noisy_bearing', axle=1, side='left', level_db=80.0) -> dict:
    return dict(type=kind, axle=axle, side=side, level_db=float(level_db))


def mount(stream: str) -> np.ndarray:
    """sensor_to_portal of an array beside the track, its +x facing the track."""
    s = 1 if stream.endswith('left') else -1
    return np.array([[0, s, 0, -0.16], [-s, 0, 0, 0.86 * s], [0, 0, 1, 0.093], [0, 0, 0, 1.0]])


class Published:
    """Stands in for LivePublisher: keeps the blocks."""

    def __init__(self):
        self.blocks = []

    def publish_audio(self, stream, entry, samples):
        self.blocks.append(SimpleNamespace(stream=stream, entry=entry, samples=samples))


def capture(cfg=None) -> AcousticCapture:
    cfg = cfg or CFG.as_dict()
    return AcousticCapture(cfg, PassPlan.from_config(cfg['capture']), mount)


def record(defects=(), *, writer=None, until=1e3, cfg=None):
    """(capture, manifest with the two arrays, published blocks) of one pass, ended at pass time `until`."""
    cap, published = capture(cfg), Published()
    manifest = dict(pass_id='pass_test', devices={}, calibration={}, streams={})
    cap.metadata(manifest['devices'], manifest['calibration'])
    cap.start(writer, generation='g', epoch=1, sound_defects=defects, publisher=published, pass_id='pass_test')
    cap.advance(until)
    cap.stop()
    cap.check()
    return cap, manifest, published.blocks
