"""Local HTTP server (stdlib): viewer files, JSON API and a server-sent event stream. Loopback only.

  GET  /                      viewer/index.html (and /viewer/<file> static files)
  GET  /api/config            instruments, presets, speed choices, source kind
  GET  /api/snapshot          current state (reconnecting browsers start from here)
  GET  /api/events            text/event-stream: meta, status, health, scan, frame, fusion, fusion_cloud, ack, connection
  GET  /api/runs              recorded passes (observation manifest summary only) and the current source
  POST /api/control           {"cmd": ..., "args": {...}} -> the simulator's (or replay's) acknowledgement
  POST /api/source            {"kind": "live"} | {"kind": "replay", "pass": ...}: switch the data source
  GET  /api/sim, POST /api/sim  live simulator process: launch options, status; {"action": "start"|"stop"}
There is no route to the simulator's python_server or to any recorded file other than through the observation reader.
"""
from __future__ import annotations

import json
import logging
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from portal_core.live import check_loopback

logger = logging.getLogger(__name__)
MAX_BODY = 1 << 16


def make_server(gateway, host: str, port: int, viewer_dir: Path, client_config: dict, *, keepalive_s: float):
    check_loopback(host, port, 'gateway')
    viewer_dir = Path(viewer_dir).resolve()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):            # route through logging, quietly
            logger.debug('%s ' + fmt, self.address_string(), *args)

        def _json(self, code: int, obj) -> None:
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _static(self, rel: str) -> None:
            path = (viewer_dir / rel).resolve()
            if not path.is_file() or not path.is_relative_to(viewer_dir):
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
            if route in ('/', '/index.html'):
                self._static('index.html')
            elif route.startswith('/viewer/'):
                self._static(route[len('/viewer/'):])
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
                    item = client.get(keepalive_s)
                    if item is None:
                        self.wfile.write(b': keepalive\n\n')
                    else:
                        event, payload = item
                        self.wfile.write(f'event: {event}\ndata: '.encode() + json.dumps(payload).encode() + b'\n\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionError, OSError):
                pass
            finally:
                gateway.hub.disconnect(client)
                self.close_connection = True

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server
