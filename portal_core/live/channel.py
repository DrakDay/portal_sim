"""Live transport on localhost (TCP), and the scan-source interface shared with replay.

Wire format per message: 4-byte big-endian header length, UTF-8 JSON header, 8-byte big-endian payload length,
payload. Header types (SENSOR_FUSION §7, §9):

  meta    observation metadata of the current acquisition epoch (allowlisted manifest keys). Sent first to every new
          subscriber, and again in stream order when a new epoch (pass) starts. The header carries 'epoch' and
          'generation' (one per simulator session, so epochs of a restarted simulator never collide).
  scan    one LiDAR scan: stream, entry; payload = raw bytes of a LIDAR_DTYPE array.
  audio   one block of one acoustic array: stream, entry (portal_core/sensors/acoustic.py, plus the acquisition
          identity); payload = raw float32 samples, channels x samples.
  frame   one camera preview frame: entry; payload = JPEG bytes.
  status  simulator state (state, epoch, pass_id, sim time, measured real-time factor, ...).
  end     publisher closed.

Every subscriber has one ordered queue with a bound per droppable kind (DROPPABLE_KINDS). When a subscriber falls
behind, the oldest message of the same kind is dropped and counted. Previews never evict scans, and recording is
never affected. Truth never travels on this channel.
"""
from __future__ import annotations

import json
import socket
import struct
import threading
import time
from collections import deque
from typing import Iterator

import numpy as np

from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT, LiveConfig
from portal_core.runs.reader import LIDAR_DTYPE, OBSERVATION_MANIFEST_KEYS
from portal_core.sensors.acoustic import validate_block

DROPPABLE_KINDS = ('scan', 'frame', 'status', 'audio')


def _send(sock: socket.socket, header: dict, payload: bytes = b'') -> None:
    h = json.dumps(header).encode()
    sock.sendall(struct.pack('>I', len(h)) + h + struct.pack('>Q', len(payload)) + payload)


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(min(n - len(buf), 1 << 20))
        if not chunk:
            raise ConnectionError('live channel closed')
        buf += chunk
    return bytes(buf)


def check_loopback(host: str, port: int, what: str) -> None:
    """Every local server and client of this project stays on loopback and away from the Isaac python_server."""
    if host not in ('127.0.0.1', 'localhost', '::1'):
        raise ValueError(f'{what} must use localhost only, got {host!r}')
    if port == ISAAC_PYTHON_SERVER_PORT:
        raise ValueError(f'{what} cannot use the Isaac python_server port {ISAAC_PYTHON_SERVER_PORT}')


class SubscriberQueue:
    """Ordered message queue of one subscriber (pure; used by LivePublisher and backend/api/hub.py).

    A message pushed with a key replaces the pending one of that key, so keyed messages are bounded by the number of keys.
    The others are bounded per kind by `limits`; a kind without a limit is never dropped.
    """

    def __init__(self, limits: dict[str, int]):
        self.limits = dict(limits)
        self.items: deque = deque()
        self.counts = {k: 0 for k in limits}
        self.dropped = {k: 0 for k in limits}

    def __len__(self) -> int:
        return len(self.items)

    def push(self, header: dict, payload: bytes = b'', *, front: bool = False, key=None) -> str | None:
        """Append (or prepend) a message; returns the kind of a dropped message, if one had to go.

        key: latest-wins identity (e.g. a stream). A queued message of the same kind and key is superseded and counted
        as dropped, so one busy stream can never evict another stream's only pending sample.
        """
        kind, dropped = header['type'], None
        if key is not None:
            for i, (h, _) in enumerate(self.items):
                if h['type'] == kind and h.get('_key') == key:
                    del self.items[i]
                    self.dropped[kind] = self.dropped.get(kind, 0) + 1
                    dropped = kind
                    break
            header = dict(header, _key=key)
        elif kind in self.limits:
            if self.counts[kind] >= self.limits[kind]:
                for i, (h, _) in enumerate(self.items):        # oldest message of the same kind
                    if h['type'] == kind and '_key' not in h:
                        del self.items[i]
                        self.counts[kind] -= 1
                        self.dropped[kind] += 1
                        dropped = kind
                        break
            self.counts[kind] += 1
        (self.items.appendleft if front else self.items.append)((header, payload))
        return dropped

    def pop(self) -> tuple[dict, bytes]:
        header, payload = self.items.popleft()
        if header['type'] in self.counts and '_key' not in header:
            self.counts[header['type']] -= 1
        return header, payload


class LivePublisher:
    """Accepts subscribers on host:port; each gets the current meta (and latest status), then the live stream."""

    def __init__(self, host: str, port: int, queue_scans: int, *, settings: LiveConfig = LiveConfig()):
        check_loopback(host, port, 'live channel')
        self.settings = settings
        family = socket.AF_INET6 if host == '::1' else socket.AF_INET
        self.server = socket.create_server((host, port), family=family)
        self.server.settimeout(settings.subscriber_poll_s)
        self.queue_scans, self.meta, self.meta_header, self.last_status = queue_scans, None, None, None
        self.limits = dict(scan=queue_scans, frame=settings.queue_frames, status=settings.queue_status,
                           audio=settings.queue_audio)
        self.clients: list[dict] = []
        self.lock = threading.Lock()
        self.recorder = None      # portal_core/runs/view_recording.py ViewRecorder, while a saved pass is open
        self.dropped = 0                                  # scans only (reported in the pass manifest); every kind below
        self.dropped_by_kind = {k: 0 for k in DROPPABLE_KINDS}
        self.closed = False
        self.listener = threading.Thread(target=self._accept, daemon=True)
        self.listener.start()

    def _accept(self):
        while True:
            try:
                sock, _ = self.server.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c = dict(sock=sock, q=SubscriberQueue(self.limits), cv=threading.Condition(), alive=True)
            with self.lock:
                if self.closed:
                    sock.close()
                    return
                if self.meta_header is not None:
                    c['q'].push(self.meta_header)
                if self.last_status is not None:
                    c['q'].push(self.last_status)
                c['thread'] = threading.Thread(target=self._pump, args=(c,), daemon=True)
                self.clients.append(c)
                c['thread'].start()

    def _pump(self, c):
        try:
            while True:
                with c['cv']:
                    while not len(c['q']):
                        c['cv'].wait()
                    header, payload = c['q'].pop()
                _send(c['sock'], header, payload)
                if header['type'] == 'end':
                    break
        except OSError:
            pass
        finally:
            c['sock'].close()
            with self.lock:
                c['alive'] = False
                self.clients.remove(c)

    def subscribers(self) -> int:
        with self.lock:
            return sum(c['alive'] for c in self.clients)

    def wait_for_subscriber(self, timeout_s: float) -> bool:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            if self.subscribers():
                return True
            time.sleep(min(self.settings.subscriber_poll_s, max(0.0, timeout_s - (time.perf_counter() - t0))))
        return False

    def set_meta(self, manifest: dict, epoch: int | None = None, generation: str | None = None) -> None:
        """Observation metadata of the current epoch. The first call releases the stream; later calls (a new pass)
        are delivered in stream order, after everything already queued for the previous epoch."""
        with self.lock:
            first = self.meta is None
            self.meta = {k: manifest[k] for k in OBSERVATION_MANIFEST_KEYS if k in manifest}
            self.meta_header = dict(type='meta', meta=self.meta, epoch=epoch, generation=generation)
            if self.closed:
                return
            for c in self.clients:
                with c['cv']:
                    c['q'].push(self.meta_header, front=first)
                    c['cv'].notify()

    def _push(self, header, payload=b''):
        with self.lock:
            if self.closed or self.meta is None:
                return
            if header['type'] == 'status':
                self.last_status = header
            for c in self.clients:
                with c['cv']:
                    kind = c['q'].push(header, payload)     # drops the oldest of this kind, never blocks acquisition
                    if kind is not None:
                        self.dropped_by_kind[kind] += 1
                        self.dropped += kind == 'scan'
                    c['cv'].notify()

    def publish_scan(self, stream: str, entry: dict, points: np.ndarray) -> None:
        if points.dtype != LIDAR_DTYPE:
            raise TypeError(f'publish_scan({stream!r}): points dtype {points.dtype}, expected LIDAR_DTYPE {LIDAR_DTYPE}')
        self._push(dict(type='scan', stream=stream, entry=entry, count=int(len(points)), published_wall=time.time()),
                   points.tobytes())

    def publish_frame(self, entry: dict, jpeg: bytes) -> None:
        """Presentation frame (JPEG). entry: epoch, pass_id, seq, sim_t, preset, width, height, ..."""
        self._push(dict(type='frame', entry=entry, published_wall=time.time()), bytes(jpeg))
        recorder = self.recorder
        if recorder is not None:
            recorder.frame(entry, jpeg)

    def publish_audio(self, stream: str, entry: dict, samples: np.ndarray) -> None:
        validate_block(entry, samples)
        self._push(dict(type='audio', stream=stream, entry=entry, published_wall=time.time()), samples.tobytes())

    def publish_status(self, status: dict) -> None:
        self._push(dict(type='status', status=status, published_wall=time.time()))
        recorder = self.recorder
        if recorder is not None:
            recorder.status(status)

    def close(self) -> None:
        deadline = time.monotonic() + self.settings.drain_timeout_s
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.server.close()
            clients = list(self.clients)
            for c in clients:
                with c['cv']:
                    c['q'].push(dict(type='end'))
                    c['cv'].notify()
        for c in clients:
            c['thread'].join(max(0.0, deadline - time.monotonic()))
        for c in clients:
            if c['thread'].is_alive():
                # Unblock sendall on subscribers that did not read within the budget.
                try:
                    c['sock'].shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                c['sock'].close()
        self.listener.join(max(0.0, deadline - time.monotonic()))


def acquisition(generation, epoch) -> dict:
    """Acquisition identity of a live or replayed pass: equal only for the same simulator session and epoch."""
    return dict(generation=generation, epoch=epoch)


class LiveSource:
    """Subscriber. iter_scans() yields dicts like Run.iter_scans: stream, entry, points, received_wall, published_wall.
    iter_messages() yields every message type (meta, scan, frame, audio, status) with 'acq', the acquisition identity: for
    scans that of the meta preceding them on this ordered channel (published synchronously by the simulation loop), for
    frames and audio the identity recorded in the entry at capture time (both are produced asynchronously)."""

    def __init__(self, host: str, port: int, connect_timeout_s: float | None = None, *, settings: LiveConfig = LiveConfig()):
        check_loopback(host, port, 'live channel')
        timeout = settings.connect_timeout_s if connect_timeout_s is None else connect_timeout_s
        deadline = time.monotonic() + timeout
        while True:
            try:
                remaining = max(0.0, deadline - time.monotonic())
                self.sock = socket.create_connection((host, port), timeout=min(settings.connect_attempt_timeout_s, remaining))
                break
            except OSError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise
                time.sleep(min(settings.connect_poll_s, remaining))
        try:
            self.sock.settimeout(max(0.001, deadline - time.monotonic()))
            header = self._read()[0]
            self.manifest, self.epoch, self.generation = header['meta'], header.get('epoch'), header.get('generation')
            self.sock.settimeout(None)
        except BaseException:
            self.sock.close()
            raise

    def _read(self):
        n = struct.unpack('>I', _recv_exact(self.sock, 4))[0]
        header = json.loads(_recv_exact(self.sock, n))
        m = struct.unpack('>Q', _recv_exact(self.sock, 8))[0]
        return header, (_recv_exact(self.sock, m) if m else b'')

    def iter_messages(self) -> Iterator[dict]:
        """Decoded messages after the initial meta: dict(type=..., ...); 'scan' as in iter_scans, 'frame' with jpeg."""
        try:
            while True:
                header, payload = self._read()
                kind, now = header['type'], time.time()
                acq = acquisition(self.generation, self.epoch)
                if kind == 'end':
                    return
                if kind == 'scan':
                    yield dict(type='scan', acq=acq, stream=header['stream'], entry=header['entry'], received_wall=now,
                               published_wall=header['published_wall'],
                               points=np.frombuffer(payload, LIDAR_DTYPE).copy())
                elif kind == 'frame':
                    # Frames are encoded asynchronously: one captured before a reset can arrive after the new meta.
                    # Its identity is the one recorded at capture time (entry), not the channel's current one.
                    entry = header['entry']
                    yield dict(type='frame', acq=acquisition(entry.get('generation', self.generation),
                                                             entry.get('epoch', self.epoch)),
                               entry=entry, jpeg=payload, received_wall=now, published_wall=header['published_wall'])
                elif kind == 'audio':
                    entry = header['entry']
                    yield dict(type='audio', acq=acquisition(entry.get('generation', self.generation),
                                                             entry.get('epoch', self.epoch)),
                               stream=header['stream'], entry=entry, received_wall=now,
                               published_wall=header['published_wall'],
                               samples=np.frombuffer(payload, np.float32).reshape(entry['channels'], entry['samples']))
                elif kind == 'meta':
                    self.manifest, self.epoch, self.generation = header['meta'], header.get('epoch'), header.get('generation')
                    yield dict(type='meta', meta=header['meta'], epoch=self.epoch, generation=self.generation,
                               acq=acquisition(self.generation, self.epoch), received_wall=now)
                elif kind == 'status':
                    yield dict(type='status', status=header['status'], received_wall=now,
                               published_wall=header['published_wall'])
        finally:
            self.sock.close()

    def iter_scans(self) -> Iterator[dict]:
        for msg in self.iter_messages():
            if msg['type'] == 'scan':
                msg = dict(msg)
                del msg['type'], msg['acq']
                yield msg
