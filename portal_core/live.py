"""Live scan transport on localhost (TCP), and the common scan-source interface shared with replay.

Wire format per message: 4-byte big-endian header length, UTF-8 JSON header, 8-byte big-endian payload length,
payload (raw bytes of a LIDAR_DTYPE array). Header types: 'meta' (observation metadata, sent to every new
subscriber), 'scan' (stream, entry), 'end'. Truth never travels on this channel.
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

from .config_schema import ISAAC_PYTHON_SERVER_PORT, LiveConfig
from .run_io import LIDAR_DTYPE, OBSERVATION_MANIFEST_KEYS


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


class LivePublisher:
    """Accepts subscribers on host:port; each gets the meta message, then scans through a bounded queue."""

    def __init__(self, host: str, port: int, queue_scans: int, *, settings: LiveConfig = LiveConfig()):
        if host not in ('127.0.0.1', 'localhost', '::1'):
            raise ValueError('live channel must bind to localhost only')
        if port == ISAAC_PYTHON_SERVER_PORT:
            raise ValueError('live channel cannot use the Isaac python_server port')
        self.settings = settings
        family = socket.AF_INET6 if host == '::1' else socket.AF_INET
        self.server = socket.create_server((host, port), family=family)
        self.server.settimeout(settings.subscriber_poll_s)
        self.queue_scans, self.meta = queue_scans, None
        self.clients: list[dict] = []
        self.lock = threading.Lock()
        self.dropped = 0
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
            c = dict(sock=sock, q=deque(), cv=threading.Condition(), alive=True)
            with self.lock:
                if self.closed:
                    sock.close()
                    return
                if self.meta is not None:
                    c['q'].append((dict(type='meta', meta=self.meta), b''))
                c['thread'] = threading.Thread(target=self._pump, args=(c,), daemon=True)
                self.clients.append(c)
                c['thread'].start()

    def _pump(self, c):
        try:
            while True:
                with c['cv']:
                    while not c['q']:
                        c['cv'].wait()
                    header, payload = c['q'].popleft()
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

    def wait_for_subscriber(self, timeout_s: float) -> bool:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            with self.lock:
                if any(c['alive'] for c in self.clients):
                    return True
            time.sleep(min(self.settings.subscriber_poll_s, max(0.0, timeout_s - (time.perf_counter() - t0))))
        return False

    def set_meta(self, manifest: dict) -> None:
        with self.lock:
            first = self.meta is None
            self.meta = {k: manifest[k] for k in OBSERVATION_MANIFEST_KEYS if k in manifest}
            if first and not self.closed:
                for c in self.clients:
                    with c['cv']:
                        c['q'].appendleft((dict(type='meta', meta=self.meta), b''))
                        c['cv'].notify()

    def _push(self, header, payload=b''):
        with self.lock:
            if self.closed or self.meta is None:
                return
            for c in self.clients:
                with c['cv']:
                    # A pending metadata header does not count against the scan queue.
                    first_scan = int(bool(c['q']) and c['q'][0][0]['type'] == 'meta')
                    if len(c['q']) - first_scan >= self.queue_scans:
                        del c['q'][first_scan]   # drop the oldest scan, never block acquisition
                        self.dropped += 1
                    c['q'].append((header, payload))
                    c['cv'].notify()

    def publish_scan(self, stream: str, entry: dict, points: np.ndarray) -> None:
        if points.dtype != LIDAR_DTYPE:
            raise TypeError(f'publish_scan({stream!r}): points dtype {points.dtype}, expected LIDAR_DTYPE {LIDAR_DTYPE}')
        self._push(dict(type='scan', stream=stream, entry=entry, count=int(len(points)), published_wall=time.time()),
                   points.tobytes())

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
                    c['q'].append((dict(type='end'), b''))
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


class LiveSource:
    """Subscriber. Iterating yields dicts like Run.iter_scans: stream, entry, points, received_wall, published_wall."""

    def __init__(self, host: str, port: int, connect_timeout_s: float | None = None, *, settings: LiveConfig = LiveConfig()):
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
            self.manifest = self._read()[0]['meta']
            self.sock.settimeout(None)
        except BaseException:
            self.sock.close()
            raise

    def _read(self):
        n = struct.unpack('>I', _recv_exact(self.sock, 4))[0]
        header = json.loads(_recv_exact(self.sock, n))
        m = struct.unpack('>Q', _recv_exact(self.sock, 8))[0]
        return header, (_recv_exact(self.sock, m) if m else b'')

    def iter_scans(self) -> Iterator[dict]:
        try:
            while True:
                header, payload = self._read()
                if header['type'] == 'end':
                    return
                if header['type'] == 'scan':
                    yield dict(stream=header['stream'], entry=header['entry'], received_wall=time.time(),
                               published_wall=header['published_wall'],
                               points=np.frombuffer(payload, LIDAR_DTYPE).copy())
        finally:
            self.sock.close()
