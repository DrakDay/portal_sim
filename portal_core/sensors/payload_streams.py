"""Names of the inspection robot's payload streams, derived from configuration.

A payload head configured under `sensors.ptz.<channel>` publishes as `ptz_<channel>`.
`sim/liveview/mission_phase.py` publishes a frame under that name, `sim/scene_builder/robot/capture.py` names the MP4
after it, and the gateway registers a device for it. A disabled head therefore registers no device, and an added one
appears in the viewer.

`sim/scene_builder/robot/payload.py` has its own RGB / THERMAL constants for prim names, because it needs `pxr` and the
gateway may not import it. They agree with `stream_name` here.
"""
from __future__ import annotations

PREFIX = 'ptz_'
LIVE_SUFFIX = '_live'
# A head's kind, for the viewer. The channel key is the modality, except that nothing in the schema
# forces it to be: a channel the gateway does not recognise still gets a device, kind 'robot'.
CHANNEL_KINDS = dict(rgb='rgb', thermal='thermal')


def default_streams() -> list[str]:
    """The heads assumed when there is no PTZ configuration to read: the shipped pair.

    Only for a replayed manifest or a test fixture. A caller that has `app_cfg` passes
    `payload_streams(app_cfg.sensors.ptz)`.
    """
    return [stream_name(c) for c in CHANNEL_KINDS]


def stream_name(channel: str) -> str:
    """The live-channel stream name of one payload head ('rgb' -> 'ptz_rgb')."""
    return f'{PREFIX}{channel}'


def live_stream_name(channel: str) -> str:
    """The stream of what a head sees between inspection points ('rgb' -> 'ptz_rgb_live').

    Apart from `stream_name`, which carries the photographs: the gateway and the viewer keep the latest frame of each
    stream, and on one stream the walk would replace the photograph a moment after it was taken.
    """
    return f'{stream_name(channel)}{LIVE_SUFFIX}'


def channel_of(stream: str) -> str | None:
    """The channel a payload stream names, or None when the stream is not one."""
    return stream[len(PREFIX):] if stream.startswith(PREFIX) else None


def payload_channels(ptz_cfg) -> list[str]:
    """Configured payload channels, in declaration order, empty when the payload is disabled.

    Accepts the typed PtzConfig or its `as_dict()` form: the gateway holds the typed object and the
    simulator passes dicts around. A channel is a sub-block with its own `resolution`; `enabled`,
    `mount_xyz_m`, `preview` and the rest are settings of the payload, not heads.
    """
    if ptz_cfg is None or not _get(ptz_cfg, 'enabled'):
        return []
    out = []
    for key in CHANNEL_KINDS:
        block = _get(ptz_cfg, key)
        if block is not None and _get(block, 'resolution') is not None:
            out.append(key)
    return out


def payload_streams(ptz_cfg) -> list[str]:
    """Live-channel stream names of every configured payload head: its photographs."""
    return [stream_name(c) for c in payload_channels(ptz_cfg)]


def live_payload_streams(ptz_cfg) -> list[str]:
    """The streams of what the heads see on the way; empty when `preview.live_rate_hz` is 0."""
    channels = payload_channels(ptz_cfg)
    if not channels or not _get(_get(ptz_cfg, 'preview'), 'live_rate_hz'):
        return []
    return [live_stream_name(c) for c in channels]


def _get(obj, key):
    if isinstance(obj, dict):
        return obj.get(key)
    return getattr(obj, key, None)
