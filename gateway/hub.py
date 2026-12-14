"""Browser fan-out. Each connected browser has a bounded queue per event kind (viewer.yaml browser.queues): a slow
or vanished browser loses its own oldest previews, counted, and never slows acquisition or fusion."""
from __future__ import annotations

import threading

from portal_core.live import SubscriberQueue

# Events not listed in browser.queues (meta, health, connection, ack) are small and always delivered.
QUEUED_KINDS = ('scan', 'frame', 'fusion', 'status')


class BrowserClient:
    def __init__(self, limits: dict[str, int]):
        self.q = SubscriberQueue(limits)
        self.cv = threading.Condition()
        self.closed = False

    def push(self, event: str, payload: dict) -> None:
        kind = 'fusion' if event == 'fusion_cloud' else event
        # Scans are latest-wins per stream so one busy stream never evicts another stream's only pending sample;
        # fusion results are latest-wins overall ('fusion') so a slow browser never receives an older stream's pose out of order.
        if event in ('scan', 'frame'):
            key = (event, payload.get('stream')) if isinstance(payload, dict) else event
        else:
            key = event
        with self.cv:
            self.q.push(dict(type=kind if kind in self.q.limits else 'other', event=event), payload,
                        key=key if kind in self.q.limits else None)
            self.cv.notify()

    def get(self, timeout_s: float):
        """Next (event, payload), or None after timeout_s (keepalive)."""
        with self.cv:
            if not len(self.q) and not self.closed:
                self.cv.wait(timeout_s)
            if not len(self.q):
                return None
            header, payload = self.q.pop()
            return header['event'], payload

    @property
    def dropped(self) -> dict:
        return dict(self.q.dropped)

    def close(self) -> None:
        with self.cv:
            self.closed = True
            self.cv.notify()


class BrowserHub:
    def __init__(self, queues):
        self.limits = {k: getattr(queues, k) for k in QUEUED_KINDS}
        self.clients: list[BrowserClient] = []
        self.lock = threading.Lock()
        self.connects = self.disconnects = 0

    def connect(self) -> BrowserClient:
        c = BrowserClient(self.limits)
        with self.lock:
            self.clients.append(c)
            self.connects += 1
        return c

    def disconnect(self, c: BrowserClient) -> None:
        c.close()
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
                self.disconnects += 1

    def broadcast(self, events) -> None:
        with self.lock:
            clients = list(self.clients)
        for event, payload in events:
            for c in clients:
                c.push(event, payload)

    def stats(self) -> dict:
        with self.lock:
            return dict(browsers=len(self.clients), connects=self.connects, disconnects=self.disconnects,
                        dropped=[c.dropped for c in self.clients])
