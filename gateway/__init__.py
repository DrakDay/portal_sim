"""Local viewer gateway (V1): live simulator or recorded pass -> browser. No Isaac imports; never reads truth.

Binds runtime.gateway (loopback only). Talks to the simulator only through the live channel (runtime.live.port) and
the control channel (runtime.live.control_port); never to the Isaac python_server.
"""
