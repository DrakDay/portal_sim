"""A recorded pass with one lossless rgb_top frame and the calibration of the shipped overhead camera."""
from __future__ import annotations

import numpy as np

from portal_core import Run, RunWriter
from portal_core.calibration.pinhole import instrument_camera_calibration
from portal_core.config import load_config
from portal_core.sensors.instruments import sensor_parameters


TOP_T = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, .935], [0, 0, 0, 1]]


def top_parameters(cfg: dict) -> dict:
    return sensor_parameters(cfg, next(i for i in cfg['instances'] if i['id'] == 'rgb_top'))


def top_camera_calibration():
    cfg = load_config(environ={}).as_dict()['sensors']
    # Measured overhead body x=-world Z, body y=world Y, body z=world X.
    T = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, .935], [0, 0, 0, 1]]
    return instrument_camera_calibration(top_parameters(cfg), cfg['camera_defaults'], T, 'portal/rgb_top')


def rgb_run(root):
    writer = RunWriter(root)
    pixels = np.arange(8 * 6 * 3, dtype=np.uint8).reshape(6, 8, 3)
    writer.write_rgb_frame('rgb_top', pixels, dict(seq=1, sim_t=1.000000001, generation='recording', epoch=9))
    writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')},
                       devices={'rgb_top': dict(kind='rgb', profile=dict(fps=30, jpeg_quality=80))},
                       calibration={'rgb_top': top_camera_calibration()}, labels={'not': 'observable'}))
    return Run(writer.dir), pixels, writer
