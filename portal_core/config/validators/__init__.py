"""Rules that span several configuration files (run once by load_config, before any runtime starts).

Rules about a single value belong in the schema (Bounds, Literal, Annotated tags). Rules that read more
than one file live here, grouped by what they are about:

* `sensors`  -- the gantry's nine instruments: optics, rates, the instance table, LiDAR returns.
* `scene`    -- the room and what stands in it: prim paths, measured geometry, cart model, 3DGS edits.
* `robot`    -- the inspection robot and the PTZ payload it carries.
* `viewer`   -- what the operator sees and the ports that carry it.
* `common`   -- helpers more than one of those needs.

`validate` keeps the order fixed, so the first violated rule is the one reported.
"""
from __future__ import annotations

from portal_core.config.errors import require
from portal_core.config.model import Config
from portal_core.config.validators import robot as _robot
from portal_core.config.validators import scene as _scene
from portal_core.config.validators import sensors as _sensors
from portal_core.config.validators import viewer as _viewer


def validate(cfg: Config) -> None:
    """Every rule that spans configuration files, in a fixed order: the first violated rule is the one reported."""
    s, c = cfg.sensors, cfg.capture
    _sensors.validate_rgb(cfg)
    _sensors.validate_lidar_hardware(cfg)
    _sensors.validate_instances(s)
    lidar_sides = {i.side for i in s.instances if i.type == 'lidar'}
    require(bool(c.lidar.sides) and len(set(c.lidar.sides)) == len(c.lidar.sides)
            and set(c.lidar.sides) <= lidar_sides, 'capture.lidar.sides', 'expected unique configured LiDAR sides')
    _scene.validate_scene_paths(cfg)
    _sensors.validate_thermal(cfg)
    _sensors.validate_pass_timing(cfg)
    _sensors.validate_seal(cfg)
    array = s.acoustic.array_geometry
    require(s.acoustic.channels == array.rows * array.cols, 'sensors.acoustic.channels', 'must equal rows × cols')
    _viewer.validate_ports(cfg)
    _scene.validate_rig_geometry(cfg)
    _viewer.validate_views_and_viewer(cfg)
    _scene.validate_cart_model(cfg)
    _scene.validate_lab_edits(cfg)
    _sensors.validate_lidar_returns(cfg)
    _robot.validate_robot(cfg)
    _scene.validate_asset_paths(cfg)
