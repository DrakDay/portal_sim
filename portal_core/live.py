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

    def __init__(self, host: str, port: int, queue_scans: int):
        if host not in ('127.0.0.1', 'localhost', '::1'):
            raise ValueError('live channel must bind to localhost only')
        self.server = socket.create_server((host, port))
        self.queue_scans, self.meta = queue_scans, None
        self.clients: list[dict] = []
        self.lock = threading.Lock()
        self.dropped = 0
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                sock, _ = self.server.accept()
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c = dict(sock=sock, q=deque(), cv=threading.Condition(), alive=True)
            with self.lock:
                self.clients.append(c)
            threading.Thread(target=self._pump, args=(c,), daemon=True).start()

    def _pump(self, c):
        try:
            if self.meta is not None:
                _send(c['sock'], dict(type='meta', meta=self.meta))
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
        c['alive'] = False

    def wait_for_subscriber(self, timeout_s: float) -> bool:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            with self.lock:
                if any(c['alive'] for c in self.clients):
                    return True
            time.sleep(0.05)
        return False

    def set_meta(self, manifest: dict) -> None:
        self.meta = {k: manifest[k] for k in OBSERVATION_MANIFEST_KEYS if k in manifest}

    def _push(self, header, payload=b''):
        with self.lock:
            clients = [c for c in self.clients if c['alive']]
        for c in clients:
            with c['cv']:
                if header['type'] == 'scan' and len(c['q']) >= self.queue_scans:
                    c['q'].popleft()            # drop the oldest live message, never block acquisition
                    self.dropped += 1
                c['q'].append((header, payload))
                c['cv'].notify()

    def publish_scan(self, stream: str, entry: dict, points: np.ndarray) -> None:
        assert points.dtype == LIDAR_DTYPE
        self._push(dict(type='scan', stream=stream, entry=entry, count=int(len(points)), published_wall=time.time()),
                   points.tobytes())

    def close(self) -> None:
        self._push(dict(type='end'))
        time.sleep(0.5)
        self.server.close()


class LiveSource:
    """Subscriber. Iterating yields dicts like Run.iter_scans: stream, entry, points, received_wall, published_wall."""

    def __init__(self, host: str, port: int, connect_timeout_s: float = 60.0):
        t0 = time.perf_counter()
        while True:
            try:
                self.sock = socket.create_connection((host, port), timeout=5)
                break
            except OSError:
                if time.perf_counter() - t0 > connect_timeout_s:
                    raise
                time.sleep(0.2)
        self.sock.settimeout(None)
        self.manifest = self._read()[0]['meta']

    def _read(self):
        n = struct.unpack('>I', _recv_exact(self.sock, 4))[0]
        header = json.loads(_recv_exact(self.sock, n))
        m = struct.unpack('>Q', _recv_exact(self.sock, 8))[0]
        return header, (_recv_exact(self.sock, m) if m else b'')

    def iter_scans(self) -> Iterator[dict]:
        while True:
            header, payload = self._read()
            if header['type'] == 'end':
                return
            if header['type'] == 'scan':
                yield dict(stream=header['stream'], entry=header['entry'], received_wall=time.time(),
                           published_wall=header['published_wall'],
                           points=np.frombuffer(payload, LIDAR_DTYPE).copy())
