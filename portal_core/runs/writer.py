"""Write runs/<pass_id>/ (generation side: sim/capture.py, later the hardware recorder).

The only module that writes truth/. Observation readers (runs.reader.Run, live.LiveSource) never open it. Truth file names
come from portal_core/runs/truth.py, imported only inside the truth writers so that importing portal_core for observation
(fusion, gateway) does not load the truth module.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from portal_core.runs.reader import LIDAR_DTYPE, SCHEMA, scan_name


def save_png(path: Path, rgb: np.ndarray, compress_level: int) -> int:
    """Lossless PNG; exclusive create (an existing sample is never replaced). Returns bytes written."""
    from PIL import Image
    image = Image.fromarray(rgb)
    if rgb.shape[2] == 4:                       # renderer RGBA buffer: alpha dropped here (in C, off the loop)
        image = image.convert('RGB')
    with Path(path).open('xb') as output:
        image.save(output, 'PNG', compress_level=int(compress_level))
        return output.tell()


def new_pass_id(prefix: str = 'pass_', *, now=None) -> str:
    """A fresh recording id: `pass_YYYYMMDD_HHMMSS` in local time.

    Issued separately from the writer because a live session needs an id for a pass it may not save: the
    gateway, the viewer and the live channel all carry `pass_id`, so an unsaved pass still has to have
    one, and it must look like a saved one rather than introduce a second format.
    """
    from datetime import datetime

    stamp = (now or datetime.now()).strftime('%Y%m%d_%H%M%S')
    return f'{prefix}{stamp}'


class RunWriter:
    """Creates runs/<pass_id>/ and writes streams; used by sim/capture.py."""

    def __init__(self, root: Path, prefix: str = 'pass_', *, reserved_root: Path | None = None,
                 pass_id: str | None = None):
        """Create runs/<pass_id>/. `pass_id` reuses an id already issued by `new_pass_id()`.

        Ids are timestamps since 2026-12-18 (the user's choice): a counter had to scan every existing
        directory to find the next free number, which made the id depend on what else happened to be on
        disk, and told you nothing about when a recording was made. A timestamp sorts chronologically by
        name and stays stable when recordings are moved or deleted.
        """
        root.mkdir(parents=True, exist_ok=True)
        self.pass_id = pass_id or new_pass_id(prefix)
        self.dir = root / self.pass_id
        try:
            self.dir.mkdir()
        except FileExistsError:
            # Two recordings inside one second, or a caller reusing an id it already wrote. Suffix rather
            # than overwrite: a recording is never silently replaced.
            for n in range(2, 100):
                self.dir = root / f'{self.pass_id}_{n}'
                try:
                    self.dir.mkdir()
                except FileExistsError:
                    continue
                self.pass_id = self.dir.name
                break
            else:
                raise FileExistsError(f'{self.dir} and 98 suffixed names are taken')
        self.index: dict[str, list] = {}
        self.frame_index: dict[str, list] = {}
        self._audio: dict[str, dict] = {}          # acoustic stream -> its open waveform

    def write_rgb_frame(self, stream: str, rgb: np.ndarray, entry: dict, *, compress_level: int = 6, executor=None):
        """Append a lossless instrument observation (RGB; an RGBA buffer is stored without alpha); never replace an
        existing sample.

        The index entry is appended here, in acquisition order. With an executor (concurrent.futures) the PNG encode and
        write run there and the Future is returned; the caller must wait for every Future before finish().
        """
        t = float(entry['sim_t'])
        if Path(stream).name != stream or stream in ('.', '..'):
            raise ValueError('RGB stream must be a single path component')
        if not np.isfinite(t) or rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] not in (3, 4):
            raise ValueError('RGB frame requires finite float64 time and uint8 HxWx3 (or HxWx4, alpha discarded) pixels')
        index = self.frame_index.setdefault(stream, [])
        if index and t <= index[-1]['sim_t']:
            raise ValueError(f'{stream}: frame times must increase strictly')
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        name = f'{t:020.9f}.png'
        if not 0 <= int(compress_level) <= 9:
            raise ValueError('PNG compress_level must be 0..9')
        index.append(dict(entry, file=name, sim_t=t, width=rgb.shape[1], height=rgb.shape[0]))
        if executor is None:
            save_png(d / name, rgb, compress_level)
            return None
        return executor.submit(save_png, d / name, rgb, compress_level)

    def write_lidar_scan(self, stream: str, points: np.ndarray, t_start: float, t_end: float, raw: dict) -> None:
        if points.dtype != LIDAR_DTYPE:
            raise TypeError(f'write_lidar_scan({stream!r}): points dtype {points.dtype}, expected LIDAR_DTYPE {LIDAR_DTYPE}')
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        name = scan_name(t_start)
        np.save(d / name, points)
        self.index.setdefault(stream, []).append(dict(file=name, t_start=t_start, t_end=t_end, points=int(len(points)), **raw))

    def write_truth(self, name: str, data) -> Path:
        from portal_core.runs import truth
        d = self.dir / truth.TRUTH_DIR
        d.mkdir(exist_ok=True)
        p = d / name
        if isinstance(data, np.ndarray):
            np.save(p, data)
        elif isinstance(data, str):
            p.write_text(data, encoding='utf-8')
        else:
            p.write_text(json.dumps(data, indent=1), encoding='utf-8')
        return p

    def write_thermal_frame(self, stream: str, raw: np.ndarray, entry: dict, *, compress_level: int = 6, executor=None):
        """Append one radiometric thermal frame (16-bit PNG, M3 contract); never replace a sample. The index entry is
        appended in acquisition order; with an executor the PNG encode/write runs there and its Future is returned."""
        from portal_core.sensors.thermal import encode_png16, validate_frame_entry
        t = float(entry['sim_t'])
        if Path(stream).name != stream or stream in ('.', '..'):
            raise ValueError('thermal stream must be a single path component')
        if raw.dtype != np.uint16 or raw.ndim != 2:
            raise ValueError('thermal frame requires an (H, W) uint16 raw image')
        index = self.frame_index.setdefault(stream, [])
        if index and t <= index[-1]['sim_t']:
            raise ValueError(f'{stream}: frame times must increase strictly')
        name = f'{t:020.9f}.png'
        record = dict(entry, file=name, sim_t=t, width=int(raw.shape[1]), height=int(raw.shape[0]))
        validate_frame_entry(record)
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        index.append(record)                  # now: keeps frame order and the increasing-time check for queued saves

        def save() -> int:
            try:
                data = encode_png16(raw, compress_level)
                with (d / name).open('xb') as output:
                    output.write(data)
            except BaseException:
                index.remove(record)          # never index a frame whose PNG was not written (review M3 round 1)
                raise
            return len(data)
        if executor is None:
            save()
            return None
        return executor.submit(save)

    def write_thermal_mask(self, stream: str, sim_t: float, mask: np.ndarray, *, compress_level: int = 6, executor=None):
        """Truth: instance-index mask of one thermal frame (truth/<stream>/<sim_t>.png)."""
        from portal_core.runs import truth
        from portal_core.sensors.thermal import encode_png16
        if Path(stream).name != stream or mask.dtype != np.uint16 or mask.ndim != 2:
            raise ValueError('thermal mask requires a single-component stream and an (H, W) uint16 mask')
        d = self.dir / truth.TRUTH_DIR / stream
        d.mkdir(parents=True, exist_ok=True)
        path = d / truth.thermal_mask_name(sim_t)

        def save() -> int:
            data = encode_png16(mask, compress_level)
            with path.open('xb') as output:
                output.write(data)
            return len(data)
        if executor is None:
            save()
            return None
        return executor.submit(save)

    def write_thermal_instances(self, stream: str, table: dict[str, str]) -> Path:
        from portal_core.runs import truth
        d = self.dir / truth.TRUTH_DIR / stream
        d.mkdir(parents=True, exist_ok=True)
        p = d / truth.THERMAL_INSTANCES_FILE
        p.write_text(json.dumps(table, indent=1), encoding='utf-8')
        return p

    def write_thermal_events(self, events: dict) -> Path:
        from portal_core.runs.truth import THERMAL_EVENTS_FILE
        return self.write_truth(THERMAL_EVENTS_FILE, events)

    def write_audio_block(self, stream: str, samples: np.ndarray, entry: dict, *, total_samples: int) -> None:
        """Append one block to runs/<id>/<stream>/waveform.npy (channels x samples, float32 Pa).

        The file is created at its full size on the first block (total_samples: what the pass window holds) and each
        block goes to its place, so nothing is held in memory; finish_audio cuts it to what arrived."""
        from portal_core.sensors.acoustic import WAVEFORM_FILE, validate_block
        validate_block(entry, samples)
        if Path(stream).name != stream or stream in ('.', '..'):
            raise ValueError('acoustic stream must be a single path component')
        rec = self._audio.get(stream)
        if rec is None:
            (self.dir / stream).mkdir(exist_ok=True)
            path = self.dir / stream / WAVEFORM_FILE
            rec = self._audio[stream] = dict(path=path, blocks=[], n=0, data=np.lib.format.open_memmap(
                path, mode='w+', dtype=np.float32, shape=(samples.shape[0], int(total_samples))))
        end = rec['n'] + samples.shape[1]
        if end > rec['data'].shape[1]:
            raise ValueError(f'{stream}: more samples than the {total_samples} the recording was opened for')
        if rec['blocks'] and entry['seq'] <= rec['blocks'][-1]['seq']:
            raise ValueError(f'{stream}: block sequence must increase strictly')
        rec['data'][:, rec['n']:end] = samples
        rec['blocks'].append(dict(entry, offset=rec['n']))
        rec['n'] = end

    def finish_audio(self, stream: str, meta: dict) -> dict:
        """Close one waveform and write its meta.json; returns {blocks, samples, bytes}."""
        from portal_core.sensors.acoustic import META_FILE
        rec = self._audio.pop(stream)
        data, path, n = rec.pop('data'), rec['path'], rec['n']
        short = n < data.shape[1]
        if short:                                   # an aborted pass: keep only what arrived
            np.save(path.with_suffix('.part.npy'), data[:, :n])
        data.flush()
        data._mmap.close()                          # Windows: a mapped file cannot be replaced
        if short:
            path.with_suffix('.part.npy').replace(path)
        (self.dir / stream / META_FILE).write_text(json.dumps(dict(meta, samples=n, blocks=rec['blocks']), indent=1),
                                                   encoding='utf-8')
        return dict(blocks=len(rec['blocks']), samples=n, bytes=path.stat().st_size)

    def write_sound_truth(self, events: dict, arrays: dict) -> None:
        """truth/sound_events.json and truth/sound_sources.npz."""
        from portal_core.runs import truth
        self.write_truth(truth.SOUND_EVENTS_FILE, events)
        np.savez(self.dir / truth.TRUTH_DIR / truth.SOUND_SOURCES_FILE, **arrays)

    def write_lidar_hits(self, stream: str, t_start: float, hit_index: np.ndarray) -> Path:
        """Per-point index into the hit prim table, same order as write_lidar_scan(stream, ..., t_start)."""
        from portal_core.runs.truth import hits_name
        return self.write_truth(hits_name(stream, t_start), hit_index)

    def write_hit_prims(self, table: dict[str, str]) -> Path:
        """{str(index): hit label}."""
        from portal_core.runs.truth import HIT_PRIMS_FILE
        return self.write_truth(HIT_PRIMS_FILE, table)

    def write_cart_trajectory(self, csv: str) -> Path:
        from portal_core.runs.truth import CART_TRAJECTORY_FILE
        return self.write_truth(CART_TRAJECTORY_FILE, csv)

    def truth_files(self) -> list[str]:
        from portal_core.runs.truth import truth_dir
        return sorted(f.name for f in truth_dir(self.dir).glob('*'))      # thermal masks: one entry per stream directory

    INCOMPLETE_MARKER = 'INCOMPLETE.json'

    def mark_incomplete(self, error: str, **context) -> Path:
        """A pass that could not be finished: leave INCOMPLETE.json (error + context) instead of / besides a manifest.
        Never raises (called while another error propagates); returns the marker path."""
        import traceback
        marker = self.dir / self.INCOMPLETE_MARKER
        try:
            marker.write_text(json.dumps(dict(pass_id=self.pass_id, schema=SCHEMA, error=error,
                                              manifest_written=(self.dir / 'manifest.json').exists(),
                                              traceback=traceback.format_exc(), **context), indent=1, default=str),
                              encoding='utf-8')
        except OSError:
            pass
        return marker

    def finish(self, manifest: dict) -> Path:
        for stream, frames in self.frame_index.items():
            with (self.dir / stream / 'frames.json').open('x', encoding='utf-8') as output:
                json.dump(frames, output, indent=1)
        for stream, scans in self.index.items():
            (self.dir / stream / 'scans.json').write_text(json.dumps(scans, indent=1), encoding='utf-8')
        manifest = dict(pass_id=self.pass_id, schema=SCHEMA, **manifest)
        p = self.dir / 'manifest.json'
        p.write_text(json.dumps(manifest, indent=1, default=str), encoding='utf-8')
        return p
