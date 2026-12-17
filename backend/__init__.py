"""Web backend: the local viewer gateway. Relays a live simulator or a recorded pass to the browser.

No Isaac Sim imports, no simulator imports, never reads truth, computes no fusion quantity (fusion/ does).

  __main__.py         python -m backend: argument parsing and wiring
  app.py              Gateway: one source -> state + fusion worker -> browsers; browser control -> source
  state.py            acquisition state, device health, event payloads (pure)
  client_config.py    what the browser needs before it draws: instruments, presets, display settings
  fusion_worker.py    online fusion on a worker thread (relays fusion/online.py results)
  sim_launcher.py     start / stop sim/live.py on request of the viewer
  profile_history.py  saved profiler sessions for the performance page
  api/                HTTP routes, static frontend files, server-sent events and their per-browser queues
  sources/            the live simulator link, or a recorded pass replayed in the same message format
"""
