"""Rules about what the operator sees and the ports that carry it: presets, point budget, panels, sockets."""
from __future__ import annotations

from portal_core.config.errors import require
from portal_core.config.model import Config
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.profiling.live_stats import SEGMENT_KEYS, STACK_KEYS


def validate_ports(cfg: Config) -> None:
    """Live, control and gateway ports: distinct and never the Isaac python_server port."""
    live, gw = cfg.runtime.live, cfg.runtime.gateway
    for key, port in (('runtime.live.port', live.port), ('runtime.live.control_port', live.control_port),
                      ('runtime.gateway.port', gw.port)):
        require(port != ISAAC_PYTHON_SERVER_PORT, key, 'reserved for Isaac python_server')
    require(len({live.port, live.control_port, gw.port}) == 3, 'runtime.live.control_port',
            'live, control and gateway ports must differ')


def validate_views_and_viewer(cfg: Config) -> None:
    """Presentation presets, browser point budget, profile-panel keys and validation views."""
    require(cfg.presentation.default_preset in cfg.presentation.presets, 'presentation.default_preset', 'unknown preset')
    vb = cfg.viewer.browser
    require(vb.min_points_per_scan <= vb.max_points_per_scan <= vb.max_points_per_scan_cap,
            'viewer.browser.max_points_per_scan',
            f'must lie in [{vb.min_points_per_scan}, {vb.max_points_per_scan_cap}]')
    require(vb.points_per_scan_step <= vb.max_points_per_scan_cap,
            'viewer.browser.points_per_scan_step',
            f'must not exceed max_points_per_scan_cap ({vb.max_points_per_scan_cap})')
    require(set(cfg.viewer.profile_panel.stack_colors) == set(STACK_KEYS), 'viewer.profile_panel.stack_colors',
            f'expected exactly the update parts {list(STACK_KEYS)}')
    require(set(cfg.viewer.profile_panel.segment_colors) == set(SEGMENT_KEYS), 'viewer.profile_panel.segment_colors',
            f'expected exactly the delay segments {list(SEGMENT_KEYS)}')
    require(bool(cfg.cart_validation.views), 'cart_validation.views', 'expected at least one view')
    for key, views in (('presentation.presets', cfg.presentation.presets), ('cart_validation.views', cfg.cart_validation.views)):
        for name, view in views.items():
            require(view.eye != view.target, f'{key}.{name}.target', 'must differ from eye')
    # A preset follows one thing or nothing: the cart moves along +X and the robot moves in X and Y, so
    # "both" has no meaning and would silently pick one.
    for name, preset in cfg.presentation.presets.items():
        require(not (preset.follow_cart and getattr(preset, 'follow_robot', False)),
                f'presentation.presets.{name}.follow_robot',
                'a preset follows the cart or the robot, not both')
        if getattr(preset, 'follow_robot', False):
            require(cfg.robot.enabled, f'presentation.presets.{name}.follow_robot',
                    'follows the inspection robot, which robot.enabled turns off')
        else:
            require(preset.stand_toward_m is None, f'presentation.presets.{name}.stand_toward_m',
                    'only a follow_robot preset has a side to choose')
