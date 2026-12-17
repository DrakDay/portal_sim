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


def make_server(gateway, host: str, port: int, frontend_dir: Path, client_config: dict, *, keepalive_s: float):
    check_loopback(host, port, 'gateway')
    frontend_dir = Path(frontend_dir).resolve()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):            # route through logging, quietly
            logger.debug('%s ' + fmt, self.address_string(), *args)

        def _json(self, code: int, obj, headers: dict | None = None) -> None:
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def _profiles(self, route: str, query: dict) -> None:
            """Saved profiler sessions (backend/profile_history.py); read-only."""
            hist = getattr(gateway, 'profile_history', None)
            if hist is None:
                self._json(404, dict(error='profile history is not available in this gateway'))
                return
            q = {k: v[-1] for k, v in query.items()}
            try:
                if route == '/api/profiles':
                    self._json(200, hist.list())
                elif route == '/api/profiles/detail':
                    self._json(200, hist.detail(q['session'], q.get('pass') or None))
                elif route == '/api/profiles/compare':
                    self._json(200, hist.compare(q['a'], q.get('a_pass') or None, q['b'], q.get('b_pass') or None))
                elif route == '/api/profiles/trace':
                    name = f"{q['session']}{'_' + q['pass'] if q.get('pass') else ''}.trace.json"
                    self._json(200, hist.trace(q['session'], q.get('pass') or None),
                               headers={'Content-Disposition': f'attachment; filename="{name}"'})
                else:
                    self._json(404, dict(error='not found'))
            except FileNotFoundError as exc:
                self._json(404, dict(error=str(exc)))
            except (KeyError, ValueError) as exc:
                self._json(400, dict(error=f'{type(exc).__name__}: {exc}'))

        def _static(self, rel: str) -> None:
            path = (frontend_dir / rel).resolve()
            if not path.is_file() or not path.is_relative_to(frontend_dir):
                self._json(404, dict(error='not found'))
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

        def do_GET(self):
            route = self.path.split('?', 1)[0]
            if route == '/api/profiles' or route.startswith('/api/profiles/'):
                self._profiles(route, parse_qs(urlsplit(self.path).query))
            elif route in ('/', '/index.html'):
                self._static('index.html')
            elif route.startswith(STATIC_PREFIXES):
                self._static(route.split('/', 2)[2])
            elif route == '/api/config':
                self._json(200, getattr(gateway, 'client_config', None) or client_config)
            elif route == '/api/sim':
                status = getattr(gateway, 'sim_status', None)
                self._json(200, status() if status else dict(enabled=False))
            elif route == '/api/runs':
                lister = getattr(gateway, 'list_runs', None)
                self._json(200, lister() if lister else dict(runs=[]))
            elif route == '/api/snapshot':
                self._json(200, gateway.snapshot())
            elif route == '/api/events':
                self._events()
            else:
                self._json(404, dict(error='not found'))

        def do_POST(self):
            route = self.path.split('?', 1)[0]
            if route not in ('/api/control', '/api/display', '/api/source', '/api/sim'):
                self._json(404, dict(error='not found'))
                return
            n = int(self.headers.get('Content-Length') or 0)
            if n <= 0 or n > MAX_BODY:
                self._json(400, dict(ok=False, error='expected a JSON body'))
                return
            try:
                body = json.loads(self.rfile.read(n))
            except ValueError:
                self._json(400, dict(ok=False, error='invalid JSON'))
                return
            handler = {'/api/control': gateway.control, '/api/display': gateway.set_display_options,
                       '/api/source': getattr(gateway, 'switch_source', None),
                       '/api/sim': getattr(gateway, 'sim_action', None)}[route]
            if handler is None:
                self._json(404, dict(error='not found'))
                return
            code, result = handler(body)
            self._json(code, result)

        def _events(self):
            # Snapshot and queue registration are atomic (Gateway.subscribe): the queue holds exactly the later events.
            snapshot, client = gateway.subscribe()
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                self.wfile.write(b'event: snapshot\ndata: ' + json.dumps(snapshot).encode() + b'\n\n')
                self.wfile.flush()
                while True:
                    item = client.get_entry(keepalive_s)
                    if item is None:
                        self.wfile.write(b': keepalive\n\n')
                        self.wfile.flush()
                        continue
                    event, payload, header = item
                    prof = profiling.get()
                    with prof.span(f'sse.write.{event}', cat='gateway') as span:
                        data = f'event: {event}\ndata: '.encode() + json.dumps(payload).encode() + b'\n\n'
                        self.wfile.write(data)
                        self.wfile.flush()
                        span.set(bytes=len(data))
                    if prof.enabled:
                        if 't_push_ns' in header:
                            prof.interval(f'sse.queue.{event}', header['t_push_ns'], cat='gateway')
                        if 'origin' in header:
                            o, now = header['origin'], time.time()
                            prof.latency_since_wall(o['name'], o['start'], now)
                            if o['path'] is not None:
                                for seg, ms in segment_samples(o['path'], o, now).items():
                                    prof.latency(f"{SEGMENT_PREFIX}{o['path']}.{seg}", ms)
            except (BrokenPipeError, ConnectionError, OSError):
                pass
            finally:
                gateway.hub.disconnect(client)
                self.close_connection = True

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server
