"""A live session without Isaac Sim: device metadata, scans, a small recorded pass, a fake control source
and a stand-in for the browser.
"""
from __future__ import annotations

import json
import socket
import threading
import time
import urllib.error
import urllib.request
from dataclasses import replace
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, Run, RunWriter
from tests.fixtures.repository import CFG


PRESETS = dict(CFG.presentation.presets)
SPEED = CFG.viewer.speed


def free_port() -> int:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def live_settings(**kw):
    return replace(CFG.runtime.live, subscriber_poll_s=0.01, connect_poll_s=0.05, connect_timeout_s=5,
                   connect_attempt_timeout_s=1, drain_timeout_s=1, **kw)


def wait_until(pred, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return False


DEVICE = dict(kind='lidar', native_channels=128, scan_period_ns=100_000_000,
              emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 128).tolist(),
              hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=1024))
META = dict(pass_id='pass_0001', devices={'lidar_left': DEVICE, 'lidar_right': DEVICE},
            calibration={'lidar_left': dict(frame_id='portal/lidar_left', sensor_to_portal=np.eye(4).tolist()),
                         'lidar_right': dict(frame_id='portal/lidar_right',
                                             sensor_to_portal=[[1, 0, 0, 0.5], [0, 1, 0, -1.0], [0, 0, 1, 0.25], [0, 0, 0, 1]])},
            streams={'lidar_left': dict(kind='lidar'), 'lidar_right': dict(kind='lidar'),
                     'presentation': dict(kind='presentation', instrument=False, frames_per_sim_s=15.0)})


def points(n=10, t0=0.0):
    p = np.zeros(n, LIDAR_DTYPE)
    p['x'], p['y'], p['z'] = 1.0, 0.0, 0.0
    p['ring'] = np.arange(n) % 4
    p['t'] = t0 + np.arange(n) * 1e-3
    return p


def instruments():
    return [dict(id=i.id, type=i.type, frame=i.frame) for i in CFG.sensors.instances]


A1, A2 = dict(generation='g1', epoch=1), dict(generation='g1', epoch=2)


def scan_msg(stream, t, wall, n=10, acq=A1):
    return dict(type='scan', acq=acq, stream=stream, entry=dict(t_start=t, t_end=t + 0.1), points=points(n, t), received_wall=wall,
                published_wall=wall - 0.002)


class FakeSource:
    def __init__(self, result=None, exc=None):
        self.calls, self.result, self.exc = [], result, exc

    def control(self, cmd, args, request_id):
        self.calls.append((cmd, args))
        if self.exc:
            raise self.exc
        return dict(self.result, id=request_id, cmd=cmd)

    def start(self):
        pass

    def close(self):
        pass


class SSEReader:
    def __init__(self, url):
        self.resp = urllib.request.urlopen(url, timeout=10)
        self.events: list[tuple[str, dict]] = []
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        event = None
        try:
            for raw in self.resp:
                line = raw.decode().rstrip('\n')
                if line.startswith('event: '):
                    event = line[7:]
                elif line.startswith('data: '):
                    self.events.append((event, json.loads(line[6:])))
        except (OSError, ValueError):
            pass

    def kinds(self, kind):
        return [p for e, p in self.events if e == kind]

    def close(self):
        self.resp.close()


def synthetic_run(tmp, scans=5):
    w = RunWriter(Path(tmp))
    for k in range(scans):
        for st in ('lidar_left', 'lidar_right'):
            w.write_lidar_scan(st, points(5, 0.1 * k), 0.1 * k, 0.1 * k + 0.1, {})
    w.finish(dict(streams={st: dict(kind='lidar') for st in ('lidar_left', 'lidar_right')}, devices=META['devices'],
                  calibration=META['calibration']))
    return Run(w.dir)
