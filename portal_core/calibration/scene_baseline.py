"""Tracked sensor-frame calibration baseline (config/scene/scene_calibration.json).

The scene build compares the frames it placed with this baseline (user-approved 2026-12-12).
"""
from __future__ import annotations

from pathlib import Path

from portal_core.config.conversion import convert
from portal_core.config.errors import require
from portal_core.config.loader import ROOT, read_json


def load_scene_calibration(root: Path = ROOT) -> dict:
    path = root / 'config' / 'scene' / 'scene_calibration.json'
    data = read_json(path)
    # The instrument set comes from sensors.instances; check_scene_calibration compares names after the build.
    require(isinstance(data, dict) and isinstance(data.get('sensors'), dict) and bool(data['sensors']),
            str(path), 'expected a non-empty sensors mapping')
    for name, sensor in data['sensors'].items():
        key = f'{path}.sensors.{name}'
        require(isinstance(sensor, dict) and set(sensor) == {'frame_id', 'origin', 'rpy_deg'}, key,
                'expected frame_id, origin and rpy_deg')
        convert(sensor['frame_id'], str, f'{key}.frame_id')
        for field in ('origin', 'rpy_deg'):
            convert(sensor[field], tuple[float, float, float], f'{key}.{field}')
    return data['sensors']


def check_scene_calibration(sensors: dict, baseline: dict) -> None:
    require(sensors.keys() == baseline.keys(), 'scene.sensors', 'sensor names differ from the calibration baseline')
    for name, expected in baseline.items():
        for key, value in expected.items():
            require(sensors[name][key] == value, f'scene.sensors.{name}.{key}', 'differs from the calibration baseline')
