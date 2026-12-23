"""What every instrument camera on this stage has in common. Needs Kit (Replicator, RTX sensors).

`RgbCapture`, `ThermalCapture` and the robot's `PayloadCapture` build an RTX camera the same way: decide a tick rate,
wrap the camera, make a render product, attach a writer or annotator, and tear them down in the right order. A
`CameraSensor`'s product is a USD prim and must not be `destroy()`ed like a Replicator handle.

## set_rendering

Rendering is started and stopped with `IHydraTexture.set_updates_enabled(bool)`; `channel_texture` below reaches it for
both channel shapes. The wrappers have no `enabled`, `set_enabled`, `pause` or `resume`, and the `RenderProduct` prim
has no `disableRender` attribute in this build (wip/explore/check_rp_toggle.py, 2026-12-20).
wip/explore/FINDINGS_render_product_pause.md records what pausing the five gantry cameras saves.
"""
from __future__ import annotations

import logging
from typing import Protocol, runtime_checkable

logger = logging.getLogger(__name__)


@runtime_checkable
class InstrumentCapture(Protocol):
    """What the session may ask of any instrument capture, whatever it records.

    `set_rendering` is here and not on a camera, because the session starts and stops whole instruments: one call per
    capture, not one per render product.
    """

    channels: dict

    def set_rendering(self, enabled: bool) -> dict:
        """Start or stop rendering every render product this capture owns. Returns {stream: state}."""
        ...

    def check(self) -> None:
        """Raise whatever failed on a worker thread or in a writer callback."""
        ...


def channel_texture(channel: dict):
    """The `IHydraTexture` behind one channel's render product, however the channel was built, or None.

    The two channel shapes keep the switch in different places:

      * `every_update`: `channel['product']` is Replicator's `HydraTexture` wrapper, which exposes `hydra_texture`;
      * `rtx_multitick`: `channel['sensor']` is a `CameraSensor`, whose public `render_product` is the `UsdRender.Product`
        prim and carries no switch. Its wrapper is private: `SensorRuntime._hydra_texture`, built by
        `isaacsim/.../impl/_sensor_base.py:1068` with the same `rep.create.render_product` call.

    Two routes that do not work (measured 2026-12-20):
      * `viewport_manager.attach_hydra_texture(path)` returns the bare path string for these products, because the prim
        carries `viewportHandle` and the function returns early;
      * `acquire_hydra_texture_factory_interface().get_hydra_texture_from_handle(viewportHandle)` crashes Kit with a
        breakpad dump, not an exception.
    """
    sensor = channel.get('sensor')
    if sensor is not None:
        # The sensor is asked first, because a multi-tick channel may also store `product`: the robot payload sets it to
        # `sensor.render_product`, the USD prim, which carries no switch.
        #
        # `_hydra_texture` is private, but the public `render_product` property is derived from its path
        # (_sensor_base.py:696-705, 1068).
        return getattr(getattr(sensor, '_hydra_texture', None), 'hydra_texture', None)
    return getattr(channel.get('product'), 'hydra_texture', None)


def set_texture_rendering(texture, enabled: bool) -> bool:
    """Switch one render product's rendering on or off. Returns the state it reports afterwards."""
    texture.set_updates_enabled(bool(enabled))
    if hasattr(texture, 'get_updates_enabled'):
        return bool(texture.get_updates_enabled())
    return bool(enabled)


def set_channels_rendering(channels: dict, enabled: bool, *, label: str = 'camera') -> dict:
    """Start or stop rendering every product of a capture's channel table. Returns {stream: state}.

    The state is read back from Kit, because a pause that did not take effect would only show as a slow mission. A channel
    whose switch cannot be found raises for the same reason.
    """
    states, unreachable = {}, []
    for stream, channel in channels.items():
        texture = channel_texture(channel)
        if texture is None or not hasattr(texture, 'set_updates_enabled'):
            unreachable.append(stream)
            continue
        states[stream] = set_texture_rendering(texture, enabled)
    if unreachable:
        raise RuntimeError(f'{label} rendering: no hydra texture found for {sorted(unreachable)}; '
                           'reporting those as switched would hide the one thing this call does')
    unexpected = sorted(s for s, state in states.items() if state is not bool(enabled))
    if unexpected:
        raise RuntimeError(f'{label} rendering: asked for {"on" if enabled else "off"}, '
                           f'Kit reports otherwise for {unexpected}')
    logger.info('%s rendering %s for %d render products', label,
                'resumed' if enabled else 'stopped', len(states))
    return states


def detach_and_destroy(channel: dict, *, attachments=('writer', 'annotator')) -> None:
    """Tear one channel down in the order Kit requires. Never raises.

    A `CameraSensor`'s `render_product` is a USD prim, NOT a Replicator handle: calling `destroy()` on
    it raises at teardown. Only a product this code created with `rep.create.render_product` owns a
    `destroy()`, which is what `channel['sensor'] is None` distinguishes. Both the RGB path and the
    payload path had to learn this separately.
    """
    for name in attachments:
        handle = channel.get(name)
        if handle is None:
            continue
        try:
            handle.detach()
        except Exception:  # noqa: BLE001 - teardown must not mask the result of the run
            logger.exception('detaching %s failed; continuing teardown', name)
    product = channel.get('product')
    if product is not None and channel.get('sensor') is None:
        try:
            product.destroy()
        except Exception:  # noqa: BLE001
            logger.exception('destroying a render product failed; continuing teardown')


def tick_rate(render_mode: str, fps: float) -> float:
    """The RTX per-sensor tick for a camera, or 0.0 when it renders every timeline update.

    A tick only takes effect with the renderer gates in `sim/runtime.MULTITICK_ARGS` AND a playing
    timeline; without the latter the product never delivers at all (measured 2026-12-20 while building
    tools/sim_probe.py, where a paused timeline produced 0 of 30 frames).
    """
    return float(fps) if render_mode == 'rtx_multitick' else 0.0
