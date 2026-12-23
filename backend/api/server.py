"""Local HTTP server (stdlib): frontend files, JSON API and a server-sent event stream. Loopback only.

  GET  /                      frontend/index.html
  GET  /frontend/<file>       static frontend files (/viewer/<file> is the former prefix, kept as an alias)
  GET  /api/config            instruments, presets, speed choices, source kind
  GET  /api/snapshot          current state (reconnecting browsers start from here)
  GET  /api/events            text/event-stream: meta, status, health, scan, frame, fusion, fusion_cloud, ack, connection
  GET  /api/runs              recorded passes (observation manifest summary only) and the current source
  POST /api/control           {"cmd": ..., "args": {...}} -> the simulator's (or replay's) acknowledgement
  POST /api/source            {"kind": "live"} | {"kind": "replay", "pass": ...}: switch the data source
  GET  /api/sim, POST /api/sim  live simulator process: launch options, status; {"action": "start"|"stop"}
  GET  /api/profiles[/detail|/compare|/trace]  saved profiler sessions (Performance page history; read-only)
  GET  /api/inspections[/detail|/photo|/gantry] archived inspections, the robot's photos, gantry pictures (read-only)
There is no route to the simulator's python_server or to any recorded file other than through the observation reader
and the photos an inspection report names.

One route is one method of ViewerHandler, listed in GET_ROUTES / POST_ROUTES; what a handler needs is on the
server (ViewerServer), not in a closure.
"""
from __future__ import annotations

import json
import logging
import mimetypes
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from portal_core import profiling
from portal_core.live import check_loopback
from portal_core.profiling.live_stats import SEGMENT_PREFIX, segment_samples

logger = logging.getLogger(__name__)
MAX_BODY = 1 << 16
STATIC_PREFIXES = ('/frontend/', '/viewer/')        # the second is the former name of the frontend directory
NOT_FOUND = dict(error='not found')
_NO_BODY = object()                                 # read_json_body() already answered the request


class ViewerHandler(BaseHTTPRequestHandler):
    """One request. Everything it needs is on self.server (see ViewerServer)."""

    protocol_version = 'HTTP/1.1'
    # Any path outside these tables is 404. A POST route names the Gateway method that answers it.
    # The four /api/profiles routes were an `if route.startswith(...)` ahead of this table and a chain
    # of elif inside one handler until Commit 4.1 (2026-12-20); their paths and payloads are unchanged.
    GET_ROUTES = {'/api/config': 'get_config', '/api/sim': 'get_sim', '/api/runs': 'get_runs',
                  '/api/snapshot': 'get_snapshot', '/api/events': 'get_events',
                  '/api/profiles': 'get_profiles', '/api/profiles/detail': 'get_profile_detail',
                  '/api/profiles/compare': 'get_profile_compare', '/api/profiles/trace': 'get_profile_trace',
                  '/api/inspections': 'get_inspections', '/api/inspections/detail': 'get_inspection_detail',
                  '/api/inspections/photo': 'get_inspection_photo',
                  '/api/inspections/gantry': 'get_inspection_gantry'}
    POST_ROUTES = {'/api/control': 'control', '/api/display': 'set_display_options',
                   '/api/source': 'switch_source', '/api/sim': 'sim_action'}
    # What a domain error from a handler becomes: a missing saved session is a 404, a malformed query or an
    # unknown session id a 400. Nothing else is caught here, so a real fault stays a 500 with a traceback in the log.
    ERROR_STATUS = ((FileNotFoundError, 404), ((KeyError, ValueError), 400))
    # Routes answered from saved profiles or inspections on disk and the request's own query string, where a
    # KeyError or a ValueError means the request was wrong rather than the gateway. Elsewhere those are
    # bugs and must stay a 500: /api/snapshot raising KeyError is a fault here, not a bad request.
    QUERY_ROUTES = frozenset({'/api/profiles', '/api/profiles/detail', '/api/profiles/compare',
                              '/api/profiles/trace', '/api/inspections', '/api/inspections/detail',
                              '/api/inspections/photo', '/api/inspections/gantry'})

    @property
    def gateway(self):
        return self.server.gateway

    def log_message(self, fmt, *args):            # route through logging, quietly
        logger.debug('%s ' + fmt, self.address_string(), *args)

    # ---------------------------------------------------------------- answering
    def send_json(self, code: int, obj, headers: dict | None = None) -> None:
        data = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def send_static(self, rel: str) -> None:
        root = self.server.frontend_dir
        path = (root / rel).resolve()
        if not path.is_file() or not path.is_relative_to(root):
            self.send_json(404, NOT_FOUND)
            return
        self.send_file(path)

    def send_file(self, path: Path) -> None:
        ctype = mimetypes.guess_type(path.name)[0] or 'application/octet-stream'
        self.send_bytes(path.read_bytes(), ctype)

    def send_bytes(self, data: bytes, ctype: str) -> None:
        if ctype.startswith('text/') or ctype in ('application/javascript',):
            ctype += '; charset=utf-8'
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def read_json_body(self):
        """The parsed body, or _NO_BODY when the request was already answered with 400."""
        n = int(self.headers.get('Content-Length') or 0)
        if n <= 0 or n > MAX_BODY:
            self.send_json(400, dict(ok=False, error='expected a JSON body'))
            return _NO_BODY
        try:
            return json.loads(self.rfile.read(n))
        except ValueError:
            self.send_json(400, dict(ok=False, error='invalid JSON'))
            return _NO_BODY

    # ---------------------------------------------------------------- routes
    def error_status(self, exc: BaseException) -> int | None:
        """The HTTP status one domain error maps to, or None when it is not one (let it be a 500)."""
        for types, code in self.ERROR_STATUS:
            if isinstance(exc, types):
                return code
        return None

    def do_GET(self):
        route = self.path.split('?', 1)[0]
        if route in ('/', '/index.html'):
            self.send_static('index.html')
        elif route.startswith(STATIC_PREFIXES):
            self.send_static(route.split('/', 2)[2])
        elif route in self.GET_ROUTES:
            handler = getattr(self, self.GET_ROUTES[route])
            if route not in self.QUERY_ROUTES:
                handler()                             # /api/events streams; the rest take no arguments
                return
            try:
                handler()
            except Exception as exc:  # noqa: BLE001 - re-raised below unless it is a mapped domain error
                code = self.error_status(exc)
                if code is None:
                    raise
                self.send_json(code, dict(error=str(exc) if code == 404 else f'{type(exc).__name__}: {exc}'))
        else:
            self.send_json(404, NOT_FOUND)

    def do_POST(self):
        route = self.path.split('?', 1)[0]
        if route not in self.POST_ROUTES:
            self.send_json(404, NOT_FOUND)
            return
        body = self.read_json_body()
        if body is _NO_BODY:
            return
        handler = getattr(self.gateway, self.POST_ROUTES[route], None)
        if handler is None:                       # a gateway without this capability (no launcher, no replay)
            self.send_json(404, NOT_FOUND)
            return
        code, result = handler(body)
        self.send_json(code, result)

    def get_config(self) -> None:
        self.send_json(200, getattr(self.gateway, 'client_config', None) or self.server.client_config)

    def get_sim(self) -> None:
        status = getattr(self.gateway, 'sim_status', None)
        self.send_json(200, status() if status else dict(enabled=False))

    def get_runs(self) -> None:
        lister = getattr(self.gateway, 'list_runs', None)
        self.send_json(200, lister() if lister else dict(runs=[]))

    def get_snapshot(self) -> None:
        self.send_json(200, self.gateway.snapshot())

    # ---- saved profiler sessions (backend/profile_history.py); read-only -------------------------------------------
    def profile_history(self):
        """The history reader, or None after answering 404 (a gateway built without one)."""
        hist = getattr(self.gateway, 'profile_history', None)
        if hist is None:
            self.send_json(404, dict(error='profile history is not available in this gateway'))
        return hist

    def query(self) -> dict:
        """The request's query string, last value of each repeated key (as the profiles routes read it)."""
        return {k: v[-1] for k, v in parse_qs(urlsplit(self.path).query).items()}

    def get_profiles(self) -> None:
        hist = self.profile_history()
        if hist is not None:
            self.send_json(200, hist.list())

    def get_profile_detail(self) -> None:
        hist = self.profile_history()
        if hist is not None:
            q = self.query()
            self.send_json(200, hist.detail(q['session'], q.get('pass') or None))

    def get_profile_compare(self) -> None:
        hist = self.profile_history()
        if hist is not None:
            q = self.query()
            self.send_json(200, hist.compare(q['a'], q.get('a_pass') or None, q['b'], q.get('b_pass') or None))

    def get_profile_trace(self) -> None:
        hist = self.profile_history()
        if hist is not None:
            q = self.query()
            name = f"{q['session']}{'_' + q['pass'] if q.get('pass') else ''}.trace.json"
            self.send_json(200, hist.trace(q['session'], q.get('pass') or None),
                           headers={'Content-Disposition': f'attachment; filename="{name}"'})

    # ---- archived inspections (backend/inspection_history.py); read-only -------------------------------------------
    def inspection_history(self):
        hist = getattr(self.gateway, 'inspection_history', None)
        if hist is None:
            self.send_json(404, dict(error='inspection history is not available in this gateway'))
        return hist

    def get_inspections(self) -> None:
        hist = self.inspection_history()
        if hist is not None:
            self.send_json(200, hist.list())

    def get_inspection_detail(self) -> None:
        hist = self.inspection_history()
        if hist is not None:
            self.send_json(200, hist.detail(self.query()['id']))

    def get_inspection_photo(self) -> None:
        hist = self.inspection_history()
        if hist is not None:
            q = self.query()
            self.send_file(hist.photo(q['id'], int(q['mission']), q['waypoint'], q['kind']))

    def get_inspection_gantry(self) -> None:
        hist = self.inspection_history()
        if hist is not None:
            q = self.query()
            self.send_bytes(hist.gantry_picture(q['id'], q['stream'], float(q['t'])), 'image/jpeg')

    # ---------------------------------------------------------------- event stream
    def get_events(self) -> None:
        # Snapshot and queue registration are atomic (Gateway.subscribe): the queue holds only the later events.
        snapshot, client = self.gateway.subscribe()
        try:
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            self.wfile.write(b'event: snapshot\ndata: ' + json.dumps(snapshot).encode() + b'\n\n')
            self.wfile.flush()
            while True:
                item = client.get_entry(self.server.keepalive_s)
                if item is None:
                    self.wfile.write(b': keepalive\n\n')
                    self.wfile.flush()
                    continue
                self._write_event(*item)
        except (BrokenPipeError, ConnectionError, OSError):
            pass
        finally:
            self.gateway.hub.disconnect(client)
            self.close_connection = True

    def _write_event(self, event: str, payload, header: dict) -> None:
        prof = profiling.get()
        with prof.span(f'sse.write.{event}', cat='gateway') as span:
            data = f'event: {event}\ndata: '.encode() + json.dumps(payload).encode() + b'\n\n'
            self.wfile.write(data)
            self.wfile.flush()
            span.set(bytes=len(data))
        if not prof.enabled:
            return
        if 't_push_ns' in header:
            prof.interval(f'sse.queue.{event}', header['t_push_ns'], cat='gateway')
        if 'origin' in header:
            o, now = header['origin'], time.time()
            prof.latency_since_wall(o['name'], o['start'], now)
            if o['path'] is not None:
                for seg, ms in segment_samples(o['path'], o, now).items():
                    prof.latency(f"{SEGMENT_PREFIX}{o['path']}.{seg}", ms)


class ViewerServer(ThreadingHTTPServer):
    """Carries what the handlers need, so no request state lives in a closure."""

    daemon_threads = True

    def __init__(self, address, gateway, frontend_dir: Path, client_config: dict, keepalive_s: float):
        self.gateway = gateway
        self.frontend_dir = Path(frontend_dir).resolve()
        self.client_config = client_config
        self.keepalive_s = keepalive_s
        super().__init__(address, ViewerHandler)


def make_server(gateway, host: str, port: int, frontend_dir: Path, client_config: dict, *, keepalive_s: float):
    check_loopback(host, port, 'gateway')
    return ViewerServer((host, port), gateway, frontend_dir, client_config, keepalive_s)
