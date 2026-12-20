"""How one camera's video block and the shared encoder preset combine into what a recorder is given.

The dataclasses are in `schema/video.py`; the rule that puts them together lives here, with the rest of
the configuration logic, because it is a *consumer* of those fields rather than another declaration of
them.

Why it exists: every camera used to read `sensors.rgb.video`, so the Basler cameras' own 2x2 binned
1224x1024 was applied to the portal's 640x480 thermal heads and to the robot's 1920x1080 PTZ head, and
switching the portal RGB video off switched all of them off (measured 2026-12-19). The encoder preset is
genuinely shared -- one NVENC configuration for the machine -- but a resolution, a rate and an on/off
switch belong to one device. `resolve_video_config` is the only way the two are combined, and it takes
the stream's OWN native resolution: it never sees, and so can never fall back to, another device's block.
"""
from __future__ import annotations

from portal_core.config.schema.video import ResolvedVideoConfig, StreamVideoConfig, VideoEncodingDefaults


def resolve_video_config(stream_cfg: StreamVideoConfig, defaults: VideoEncodingDefaults, *,
                         native_resolution: tuple[int, int], native_rate_hz: float) -> ResolvedVideoConfig:
    """Combine one camera's video block with the shared encoder preset.

    `native_resolution` and `native_rate_hz` are THIS camera's acquisition values, which is the whole
    point: an unset resolution falls back to the camera's own frames, so no device can inherit another
    device's size. Both arguments are required for that reason -- there is no default to fall back to.
    """
    width, height = (stream_cfg.resolution if stream_cfg.resolution is not None else native_resolution)
    if width <= 0 or height <= 0:
        raise ValueError(f'video resolution must be positive, got {(width, height)}')
    rate = float(stream_cfg.rate_hz if stream_cfg.rate_hz is not None else native_rate_hz)
    if not rate > 0:
        raise ValueError(f'video rate_hz must be positive, got {rate}')
    return ResolvedVideoConfig(
        enabled=bool(stream_cfg.enabled),
        resolution=(int(width), int(height)),
        rate_hz=rate,
        codec=stream_cfg.codec if stream_cfg.codec is not None else defaults.codec,
        fallback_codec=(stream_cfg.fallback_codec if stream_cfg.fallback_codec is not None
                        else defaults.fallback_codec),
        nvenc_params=tuple(stream_cfg.nvenc_params if stream_cfg.nvenc_params is not None
                           else defaults.nvenc_params),
        quality=int(stream_cfg.quality if stream_cfg.quality is not None else defaults.quality),
        max_queue=int(stream_cfg.max_queue if stream_cfg.max_queue is not None else defaults.max_queue),
    )


def resolve_video_mapping(stream_cfg: dict, defaults: dict, *, native_resolution, native_rate_hz) -> dict:
    """resolve_video_config for the plain-mapping consumers in sim/ (Config.as_dict()), same rules.

    sim/ works on the resolved mapping rather than the dataclasses, so it gets the same function rather
    than a second implementation of the fallback order.
    """
    stream = StreamVideoConfig(
        enabled=bool(stream_cfg['enabled']),
        resolution=None if stream_cfg.get('resolution') is None else tuple(stream_cfg['resolution']),
        rate_hz=stream_cfg.get('rate_hz'),
        codec=stream_cfg.get('codec'),
        fallback_codec=stream_cfg.get('fallback_codec'),
        nvenc_params=None if stream_cfg.get('nvenc_params') is None else tuple(stream_cfg['nvenc_params']),
        quality=stream_cfg.get('quality'),
        max_queue=stream_cfg.get('max_queue'),
    )
    preset = VideoEncodingDefaults(codec=defaults['codec'], fallback_codec=defaults['fallback_codec'],
                                   nvenc_params=tuple(defaults['nvenc_params']), quality=defaults['quality'],
                                   max_queue=defaults['max_queue'])
    resolved = resolve_video_config(stream, preset, native_resolution=tuple(native_resolution),
                                    native_rate_hz=float(native_rate_hz))
    return dict(enabled=resolved.enabled, resolution=list(resolved.resolution), rate_hz=resolved.rate_hz,
                codec=resolved.codec, fallback_codec=resolved.fallback_codec,
                nvenc_params=list(resolved.nvenc_params), quality=resolved.quality,
                max_queue=resolved.max_queue)
