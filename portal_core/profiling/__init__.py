"""Opt-in timeline profiler shared by the simulator and the backend (runtime.profiling, default off).

  recorder.py    Profiler, ProfileSession, GPU / process samplers and the process-wide profiler (get / install / start)
  analysis.py    statistics of a saved session: pass windows, per-update breakdown, latencies, comparison, Markdown
  live_stats.py  rolling-window statistics published to the viewer's performance page

Instrumented code calls `profiling.get()`; with profiling off that is a NullProfiler whose calls do nothing.
"""
from portal_core.profiling.recorder import (  # noqa: F401
    FORMAT, LATENCY, NULL, SESSION_NAME, TRACE_SUFFIX, GpuSampler, NullProfiler, ProcessSampler, Profiler, ProfileSession,
    child_environment, current_session, default_session_name, get, install, measure_span_overhead_ns,
    parse_nvidia_smi_line, start, start_from_config,
)
