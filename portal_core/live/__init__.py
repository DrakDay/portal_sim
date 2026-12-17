"""Live channel between the simulator (later: a hardware recorder) and its consumers. Loopback only.

  channel.py  publisher / subscriber of scans, frames and status, and the scan-source interface shared with replay
  control.py  control commands, the acquisition state machine and the control channel (server and client)
  metrics.py  measured rates and real-time factor (nothing machine-specific is assumed)
"""
from portal_core.live.channel import LivePublisher, LiveSource, SubscriberQueue, acquisition, check_loopback  # noqa: F401
