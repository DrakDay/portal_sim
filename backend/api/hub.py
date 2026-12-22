"""Browser fan-out. Each connected browser has a bounded queue per event kind (viewer.yaml browser.queues): a slow
or vanished browser loses its own oldest previews, counted, and never slows acquisition or fusion."""
from __future__ import annotations

import threading
import time

from portal_core import profiling
from portal_core.live import SubscriberQueue

from backend.subscriptions import default_subscriptions, frame_probe, wants_event

# Events not listed in browser.queues (meta, health, connection, ack) are small and always delivered.
QUEUED_KINDS = ('scan', 'frame', 'fusion', 'status')


def sse_latency_name(event: str, tag: str) -> str:
    """Profiler name of the delay from a simulator stamp (tag, e.g. 'scan.publish') to this event's SSE write:
    '<tag>_to_sse' for the event the tag names, '<tag>_to_sse.<event>' for other events derived from the same message."""
    return f'{tag}_to_sse' if event == tag.split('.', 1)[0] else f'{tag}_to_sse.{event}'


class BrowserClient:
    def __init__(self, limits: dict[str, int], client_id: str = 'c-0'):
        self.client_id = client_id
        self.q = SubscriberQueue(limits)
        self.cv = threading.Condition()
        self.closed = False
        # Display-only per-client stream filter (default = all streams, backwards-compatible).
        # Fusion, recording, and device health are completely unaffected by browser subscriptions.
        self._subs: dict = default_subscriptions()

    def set_subscription(self, *, presentation: bool | None = None, scans: bool | None = None,
                         rgb_streams: set[str] | frozenset[str] | None = ...,
                         thermal_streams: set[str] | frozenset[str] | None = ...,
                         robot: bool | None = None) -> dict:
        with self.cv:
            prev = dict(self._subs)
            if presentation is not None:
                self._subs['presentation'] = bool(presentation)
            if scans is not None:
                self._subs['scans'] = bool(scans)
            if rgb_streams is not ...:
                self._subs['rgb_streams'] = None if rgb_streams is None else frozenset(rgb_streams)
            if thermal_streams is not ...:
                self._subs['thermal_streams'] = None if thermal_streams is None else frozenset(thermal_streams)
            if robot is not None:
                self._subs['robot'] = bool(robot)
            return prev

    def subscriptions(self) -> dict:
        with self.cv:
            rs = self._subs['rgb_streams']
            ts = self._subs['thermal_streams']
            out = dict(presentation=self._subs['presentation'], scans=self._subs['scans'],
                       rgb_streams=None if rs is None else sorted(rs),
                       robot=bool(self._subs['robot']))
            if ts is not None:
                out['thermal_streams'] = sorted(ts)
            return out

    def wants(self, event: str, payload) -> bool:
        """Whether this browser asked for this event (backend/subscriptions.py, the one classifier)."""
        with self.cv:
            return wants_event(self._subs, event, payload)

    def push(self, event: str, payload: dict, origin: dict | None = None) -> None:
        """origin: Gateway.message_origin() stamps this event descends from (profiling only): the SSE writer records
        the cumulative delay '<tag>_to_sse[.<event>]', the time the event waited in this queue and, for the events in
        origin['paths'], the segments 'seg.<path>.*' (portal_core/profiling/live_stats.py segment_samples)."""
        kind = {'fusion_cloud': 'fusion', 'acoustic': 'frame'}.get(event, event)     # the bounded queue it shares
        # Scans are latest-wins per stream so one busy stream never evicts another stream's only pending sample;
        # fusion results are latest-wins overall ('fusion') so a slow browser never receives an older stream's pose out of order.
        if event in ('scan', 'frame', 'acoustic'):
            key = (event, payload.get('stream')) if isinstance(payload, dict) else event
        else:
            key = event
        with self.cv:
            # The same question `wants()` answers, asked once rather than re-derived here. The inline
            # copy this replaces had no robot branch, so a robot PTZ frame reached a browser only when
            # it also had the presentation stream on -- which the robot page does not (2026-12-20).
            if not wants_event(self._subs, event, payload):
                return
            header = dict(type=kind if kind in self.q.limits else 'other', event=event)
            prof = profiling.get()
            if prof.enabled:
                header['t_push_ns'] = prof.now_ns()
                if origin is not None:
                    header['origin'] = dict(name=sse_latency_name(event, origin['tag']), path=origin['paths'].get(event),
                                            start=origin['start'], published=origin.get('published'),
                                            received=origin.get('received'), queued=time.time())
            self.q.push(header, payload, key=key if kind in self.q.limits else None)
            self.cv.notify()

    def get(self, timeout_s: float):
        """Next (event, payload), or None after timeout_s (keepalive)."""
        item = self.get_entry(timeout_s)
        return None if item is None else item[:2]

    def get_entry(self, timeout_s: float):
        """Next (event, payload, header), or None after timeout_s; header carries the profiling stamps, if any."""
        with self.cv:
            if not len(self.q) and not self.closed:
                self.cv.wait(timeout_s)
            if not len(self.q):
                return None
            header, payload = self.q.pop()
            return header['event'], payload, header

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
        with self.lock:
            self.connects += 1
            c = BrowserClient(self.limits, client_id=f'c-{self.connects}')
            self.clients.append(c)
        return c

    def disconnect(self, c: BrowserClient) -> None:
        c.close()
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
                self.disconnects += 1

    def get_client(self, client_id: str) -> BrowserClient | None:
        with self.lock:
            for c in self.clients:
                if c.client_id == client_id:
                    return c
        return None

    def any_wants_scans(self) -> bool:
        with self.lock:
            clients = list(self.clients)
            no_ever = self.connects == 0
        if not clients:
            return no_ever
        return any(c.wants('scan', None) for c in clients)

    def any_wants_frame(self, stream: str, instrument: bool, kind: str | None = None, *,
                        robot: bool = False) -> bool:
        """Whether any connected browser wants this stream's pictures, asked before one is encoded.

        `robot` must be passed for the inspection robot's payload cameras: the gateway cannot tell a PTZ
        stream from an instrument one by name, and without the flag the probe was gated by the
        presentation subscription, so a robot page with presentation off reported "nobody wants it" and
        the frames were never encoded (2026-12-20).
        """
        with self.lock:
            clients = list(self.clients)
            no_ever = self.connects == 0
        if not clients:
            return no_ever
        probe = frame_probe(stream, instrument, kind, robot=robot)
        return any(c.wants('frame', probe) for c in clients)

    def broadcast(self, events, origin: tuple | None = None) -> None:
        with self.lock:
            clients = list(self.clients)
        for event, payload in events:
            for c in clients:
                c.push(event, payload, origin)

    def stats(self) -> dict:
        with self.lock:
            return dict(browsers=len(self.clients), connects=self.connects, disconnects=self.disconnects,
                        dropped=[c.dropped for c in self.clients])
