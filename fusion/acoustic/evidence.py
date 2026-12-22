"""Abnormal-sound candidates per axle end, from beamformed blocks and fusion's own cart track.

Each block becomes a power map over a fixed portal grid (beamforming.py). When the cart's position is known, the maps
are read where each axle end was during that block. An axle end is measured by the array on its own side, over the
blocks in which it passed within `gate_m` of the array, so all four are measured at the same short distance.

A loud source is also heard, weaker, when the array listens to the other axle or the other side. The response of the
array to that is known from geometry alone, so the four source powers are solved together (non-negative, Gauss-Seidel;
DAMAS with one unknown per axle end) and a neighbour of a faulty bearing is not reported for its neighbour's noise.

What cannot be separated here: the bearing and the wheel of one axle end lie almost on one line from the array, 0.06 m
apart in depth. The candidate is therefore the axle end, `axle_<n>_<side>`, with both parts listed as possible.
"""
from __future__ import annotations

import re

import numpy as np

from fusion.acoustic.beamforming import ShortTimeSpectrum, SteeredPoints, point_response
from portal_core.sensors.acoustic import KIND, microphones_m, pressure_db, to_portal, validate_block

RESPONSE_STEP_M = 0.005         # the array's geometric response is computed per cart position on this step and kept
_PART = re.compile(r'(?P<component>[a-z]+)_(?P<axle>\d+)_(?P<side>left|right)')


def axle_ends(nominal_parts: list[dict]) -> list[dict]:
    """The nominal parts grouped by axle and side: name axle_<n>_<side>, mean position, the parts it stands for, and
    the radius about that position that holds them all."""
    groups: dict[str, list[dict]] = {}
    for part in nominal_parts:
        m = _PART.fullmatch(part['name'])
        if m is not None:
            groups.setdefault(f"axle_{m['axle']}_{m['side']}", []).append(part)
    ends = []
    for name, parts in sorted(groups.items()):
        xyz = np.mean([p['xyz_m'] for p in parts], axis=0)
        ends.append(dict(name=name, side=name.rsplit('_', 1)[1], parts=[p['name'] for p in parts], xyz=xyz,
                         radius_m=float(max(np.linalg.norm(p['xyz_m'] - xyz) + p['radius_m'] for p in parts))))
    return ends


def solve_sources(response: np.ndarray, measured: np.ndarray, iterations: int = 200) -> np.ndarray:
    """Non-negative source powers x with response @ x ~ measured (Gauss-Seidel)."""
    x = np.maximum(measured, 0.0)
    for _ in range(iterations):
        for i in range(len(x)):
            rest = float(response[i] @ x) - response[i, i] * x[i]
            x[i] = max(0.0, (measured[i] - rest) / response[i, i])
    return x


class AcousticMapper:
    def __init__(self, manifest: dict, cfg: dict, nominal_parts: list[dict]):
        """cfg: fusion.acoustic. Arrays, their microphones and rates come from the recorded devices."""
        self.c = cfg
        self.ends = axle_ends(nominal_parts)
        self.arrays: dict[str, dict] = {}
        for stream, dev in sorted((manifest.get('devices') or {}).items()):
            if dev.get('kind') == KIND:
                T = np.asarray(manifest['calibration'][stream]['sensor_to_portal'], np.float64)
                side = 'left' if T[1, 3] >= 0 else 'right'
                own = [e for e in self.ends if e['side'] == side]
                if own:
                    self.arrays[stream] = self._array(dev['effective'], T, side, own)
        self.track: list[tuple[float, float]] = []         # (t, cart displacement) from fusion, time-ordered
        self.levels: list[dict] = []
        self.evidence_t: float | None = None

    def _array(self, eff: dict, T: np.ndarray, side: str, own: list[dict]) -> dict:
        """Steering and running state of one array: the track line at axle height, and the image for display."""
        cfg, g = self.c, self.c['grid']
        mics, origin = to_portal(microphones_m(eff['array_geometry']), T), T[:3, 3]
        x = origin[0] + np.arange(-g['half_width_m'], g['half_width_m'] + g['step_m'] / 2, g['step_m'])
        z = np.arange(g['z_m'][0], g['z_m'][1] + g['step_m'] / 2, g['step_m'])
        y, track_z = (float(np.mean([e['xyz'][k] for e in own])) for k in (1, 2))
        zz, xx = np.meshgrid(z, x, indexing='ij')
        image = np.column_stack([xx.ravel(), np.full(xx.size, y), zz.ravel()])
        track = np.column_stack([x, np.full(len(x), y), np.full(len(x), track_z)])
        stft = ShortTimeSpectrum(eff['delivered_rate_hz'], cfg['fft_size'])
        bins, c = stft.band(cfg['band_hz']), cfg['speed_of_sound_mps']
        f = stft.frequencies[bins]
        return dict(origin=origin, mics=mics, stft=stft, bins=bins, x=x, z=z, y=y, own=own,
                    track=SteeredPoints(track, mics, f, c), image=SteeredPoints(image, mics, f, c),
                    f=f, response={}, block_s=float(eff['block_s']), t=[], power=[], newest_t=None,
                    last_seq=None, blocks=0, missing=0, latest=None)

    # ---- intake ----------------------------------------------------------------------------------------------------
    def add_block(self, stream: str, entry: dict, samples: np.ndarray) -> bool:
        """Beamform one block. False when the stream is not one of the arrays or the block is a repeat."""
        a = self.arrays.get(stream)
        if a is None:
            return False
        validate_block(entry, samples)
        if entry['sample_rate_hz'] != a['stft'].rate:
            raise ValueError(f"{stream}: block at {entry['sample_rate_hz']} Hz, the device declares {a['stft'].rate:g}")
        seq = int(entry['seq'])
        expected = 0 if a['last_seq'] is None else a['last_seq'] + 1
        if seq < expected:
            return False
        spectrum = a['stft'](samples)
        power = a['track'].power(spectrum[:, :, a['bins']])
        a['missing'] += seq - expected
        a['t'].append(0.5 * (entry['t_start'] + entry['t_end']))
        a['power'].append(power)
        a['last_seq'], a['newest_t'] = seq, float(entry['t_end'])
        a['blocks'] += 1
        a['latest'] = dict(t_start=float(entry['t_start']), t_end=float(entry['t_end']), spectrum=spectrum)
        return True

    def note_cart(self, t: float, displacement: float | None, evidence_t: float | None) -> None:
        """Fusion's cart displacement at time t. Scans of the two LiDARs may share t; the later estimate stands."""
        self.evidence_t = evidence_t
        if displacement is None:
            return
        if self.track and t <= self.track[-1][0]:
            if t == self.track[-1][0]:
                self.track[-1] = (float(t), float(displacement))
            return
        self.track.append((float(t), float(displacement)))

    # ---- levels ----------------------------------------------------------------------------------------------------
    def update(self, cart_center_x: float) -> list[dict]:
        """Source level of every measured axle end, given the cart centre in fusion's cart frame.

        nominal_cart_m, radius_m: where the axle end is by the configured part table, in the frame of a hotspot's
        centroid_cart_m. The sound chose which end; it did not measure this position."""
        self.levels = []
        if len(self.track) < 2:
            return self.levels
        tt, ss = (np.array(v) for v in zip(*self.track))
        measured, windows = {}, {}
        for stream, a in self.arrays.items():
            t = np.array(a['t'])
            inside = (t >= tt[0]) & (t <= tt[-1])
            if not inside.any():
                continue
            centre = cart_center_x + np.interp(t, tt, ss)
            for end in a['own']:
                x = centre + end['xyz'][0]
                use = np.flatnonzero(inside & (np.abs(x - a['origin'][0]) <= self.c['gate_m']))
                if len(use) >= self.c['min_blocks']:
                    measured[end['name']] = float(np.mean([np.interp(x[k], a['x'], a['power'][k]) for k in use]))
                    windows[end['name']] = (stream, use, centre)
        ends = [e for e in self.ends if e['name'] in measured]
        if not ends:
            return self.levels
        response = np.zeros((len(ends), len(ends)))
        columns = [self.ends.index(e) for e in ends]
        for i, end in enumerate(ends):
            stream, use, centre = windows[end['name']]
            response[i] = np.mean([self._response(self.arrays[stream], columns[i], centre[k]) for k in use],
                                  axis=0)[columns]
        level = pressure_db(solve_sources(response, np.array([measured[e['name']] for e in ends])))
        for end, db in zip(ends, np.maximum(level, self.c['floor_db'])):
            stream, use, _ = windows[end['name']]
            a = self.arrays[stream]
            self.levels.append(dict(name=end['name'], stream=stream, level_db=float(db), blocks=int(len(use)),
                                    parts=list(end['parts']), radius_m=end['radius_m'],
                                    nominal_cart_m=[float(cart_center_x + end['xyz'][0]), *map(float, end['xyz'][1:])],
                                    t_first=float(a['t'][use[0]] - a['block_s'] / 2),
                                    t_last=float(a['t'][use[-1]] + a['block_s'] / 2)))
        return self.levels

    def _response(self, a: dict, end: int, centre: float) -> np.ndarray:
        """What this array reads at axle end `end` for a unit source on each axle end, with the cart at `centre`."""
        step = round(centre / RESPONSE_STEP_M)
        if (end, step) not in a['response']:
            at = np.array([e['xyz'] + [step * RESPONSE_STEP_M, 0.0, 0.0] for e in self.ends])
            a['response'][end, step] = point_response(at[end:end + 1], at, a['mics'], a['f'],
                                                      self.c['speed_of_sound_mps'])[0]
        return a['response'][end, step]

    def candidates(self, position_streams: list[str]) -> list[dict]:
        """Axle ends louder than min(abs_threshold_db, reference + rise_db), loudest first.

        The reference is the second-quietest measured end, so up to two loud ends of four do not raise it. With one
        end measured there is nothing to compare with and only the absolute threshold applies. An end more than
        dynamic_range_db below the loudest is never reported: what is left there may be the loud one's residue.
        position_streams: the LiDARs whose track placed the sound on the axle end."""
        if not self.levels:
            return []
        ordered = sorted(v['level_db'] for v in self.levels)
        reference = ordered[1] if len(ordered) > 1 else None
        threshold = float(self.c['abs_threshold_db'])
        if reference is not None:
            threshold = min(threshold, reference + float(self.c['rise_db']))
        threshold = max(threshold, ordered[-1] - float(self.c['dynamic_range_db']))
        return [dict(id=f"sound_{v['name']}", part=v['name'], level_db=v['level_db'], reference_db=reference,
                     threshold_db=threshold, blocks=v['blocks'], part_candidates=[dict(name=p) for p in v['parts']],
                     evidence=dict(streams=sorted({v['stream'], *position_streams}), t_first=v['t_first'],
                                   t_last=v['t_last']))
                for v in sorted(self.levels, key=lambda v: -v['level_db']) if v['level_db'] > threshold]

    # ---- reporting -------------------------------------------------------------------------------------------------
    def coverage(self) -> dict:
        """Per array: blocks received and lost, and which of its axle ends were measured.

        waiting: the array is behind the last scan that saw the cart, so its answer may still change."""
        done = {v['name'] for v in self.levels}
        return {s: dict(blocks=a['blocks'], missing=a['missing'], newest_t=a['newest_t'],
                        measured=[e['name'] for e in a['own'] if e['name'] in done],
                        unmeasured=[e['name'] for e in a['own'] if e['name'] not in done],
                        waiting=self.evidence_t is not None
                        and (a['newest_t'] is None or a['newest_t'] < self.evidence_t - a['block_s'] - 1e-6))
                for s, a in self.arrays.items()}

    def images(self, seen: dict | None = None) -> dict:
        """The latest block of each array for display, except where `seen[stream]` is already its end time.

        A source-level map over portal x-z, not below floor_db, and the spectrum at the microphones, in dB per bin.
        Computed here and not per block, so a replay without a viewer does not pay for it."""
        def db(power, floor):
            return [round(float(v), 1) for v in np.maximum(pressure_db(power), floor)]

        out = {}
        for s, a in self.arrays.items():
            latest = a['latest']
            if latest is None or (seen or {}).get(s) == latest['t_end']:
                continue
            f, spectrum = a['stft'].frequencies, latest['spectrum']
            keep = (f > 0) & (f <= float(self.c['spectrum_max_hz']))
            out[s] = dict(t_start=latest['t_start'], t_end=latest['t_end'], x_m=[float(a['x'][0]), float(a['x'][-1])],
                          z_m=[float(a['z'][0]), float(a['z'][-1])], y_m=a['y'], nx=len(a['x']), nz=len(a['z']),
                          level_db=db(a['image'].power(spectrum[:, :, a['bins']]), self.c['floor_db']), band_hz=list(self.c['band_hz']),
                          spectrum_hz=[round(float(v), 1) for v in f[keep]],
                          spectrum_db=db((np.abs(spectrum[:, :, keep]) ** 2).mean(axis=(0, 1)), 0.0))
        return out
