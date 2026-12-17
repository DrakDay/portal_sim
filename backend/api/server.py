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
  GET  /api/profiles[/detail|/compare|/trace]  saved profiler sessions (性能 page history; read-only)
There is no route to the simulator's python_server or to any recorded file other than through the observation reader.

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
    GET_ROUTES = {'/api/config': 'get_config', '/api/sim': 'get_sim', '/api/runs': 'get_runs',
                  '/api/snapshot': 'get_snapshot', '/api/events': 'get_events'}
    POST_ROUTES = {'/api/control': 'control', '/api/display': 'set_display_options',
                   '/api/source': 'switch_source', '/api/sim': 'sim_action'}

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
        data = path.read_bytes()
        ctype = mimetypes.guess_type(path.name)[0] or 'application/octet-stream'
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
    def do_GET(self):
        route = self.path.split('?', 1)[0]
        if route == '/api/profiles' or route.startswith('/api/profiles/'):
            self.get_profiles(route, parse_qs(urlsplit(self.path).query))
        elif route in ('/', '/index.html'):
            self.send_static('index.html')
        elif route.startswith(STATIC_PREFIXES):
            self.send_static(route.split('/', 2)[2])
        elif route in self.GET_ROUTES:
            getattr(self, self.GET_ROUTES[route])()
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

    def get_profiles(self, route: str, query: dict) -> None:
        """Saved profiler sessions (backend/profile_history.py); read-only."""
        hist = getattr(self.gateway, 'profile_history', None)
        if hist is None:
            self.send_json(404, dict(error='profile history is not available in this gateway'))
            return
        q = {k: v[-1] for k, v in query.items()}
        try:
            if route == '/api/profiles':
                self.send_json(200, hist.list())
            elif route == '/api/profiles/detail':
                self.send_json(200, hist.detail(q['session'], q.get('pass') or None))
            elif route == '/api/profiles/compare':
                self.send_json(200, hist.compare(q['a'], q.get('a_pass') or None, q['b'], q.get('b_pass') or None))
            elif route == '/api/profiles/trace':
                name = f"{q['session']}{'_' + q['pass'] if q.get('pass') else ''}.trace.json"
                self.send_json(200, hist.trace(q['session'], q.get('pass') or None),
                               headers={'Content-Disposition': f'attachment; filename="{name}"'})
            else:
                self.send_json(404, NOT_FOUND)
        except FileNotFoundError as exc:
            self.send_json(404, dict(error=str(exc)))
        except (KeyError, ValueError) as exc:
            self.send_json(400, dict(error=f'{type(exc).__name__}: {exc}'))

    # ---------------------------------------------------------------- event stream
    def get_events(self) -> None:
        # Snapshot and queue registration are atomic (Gateway.subscribe): the queue holds exactly the later events.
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
