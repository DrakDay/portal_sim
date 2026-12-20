"""Rules about the room and the things standing in it: prim paths, measured geometry, cart model, 3DGS edits."""
from __future__ import annotations

from dataclasses import fields
from typing import get_args

from portal_core.config.errors import require
from portal_core.config.model import Config
from portal_core.config.resources import is_under, resolve_path
from portal_core.config.schema.cart_model import MaterialName
from portal_core.config.validators.common import PRIM_PATH, under_prim


def validate_scene_paths(cfg: Config) -> None:
    paths = cfg.scene.paths
    for name in fields(paths):
        value = getattr(paths, name.name)
        require(PRIM_PATH.fullmatch(value) is not None, f'scene.paths.{name.name}', f'invalid USD prim path {value!r}')
    require(paths.world.count('/') == 1, 'scene.paths.world', 'expected a single root prim')
    for name in fields(paths):
        if name.name != 'world':
            require(under_prim(getattr(paths, name.name), paths.world), f'scene.paths.{name.name}', f'must be under {paths.world}')
    for child, parent in (('sensors', 'portal'),):
        require(under_prim(getattr(paths, child), getattr(paths, parent)), f'scene.paths.{child}', f'must be under scene.paths.{parent}')
    # The unified room mesh is hidden from the cameras: the picture comes from the 3DGS, and the closed
    # proxy shell would otherwise block the dome and sun light (2026-12-12 measurement, see scene.yaml).
    require(paths.room_unified in cfg.scene.camera_hidden_paths, 'scene.camera_hidden_paths',
            f'must include scene.paths.room_unified ({paths.room_unified})')
    require(paths.room_unified in cfg.scene.shadow_excluded_paths, 'scene.shadow_excluded_paths',
            f'must include scene.paths.room_unified ({paths.room_unified})')
    # The cart Xform holds exactly one child, the component (sim/scene_builder/checks.py check_single_mesh_cart).
    require(paths.cart_component.rsplit('/', 1)[0] == paths.cart, 'scene.paths.cart_component',
            f'must be a direct child of scene.paths.cart ({paths.cart}/<name>)')
    for key, values in (('scene.camera_hidden_paths', cfg.scene.camera_hidden_paths),
                        ('scene.shadow_excluded_paths', cfg.scene.shadow_excluded_paths),
                        ('capture.lidar.replace_static_roots', cfg.capture.lidar.replace_static_roots),
                        ('presentation.camera_path', (cfg.presentation.camera_path,))):
        for path in values:
            require(PRIM_PATH.fullmatch(path) is not None, key, f'invalid USD prim path {path!r}')
            require(under_prim(path, paths.world), key, f'{path!r} must be under {paths.world}')
    missing = {i.type for i in cfg.sensors.instances} - set(cfg.scene.display_colors.sensor)
    require(not missing, 'scene.display_colors.sensor', f'missing colours for {sorted(missing)}')


def validate_rig_geometry(cfg: Config) -> None:
    """Measured gauge, posts around the track, rail profile and the fusion corridor against the cart height."""
    p, lab = cfg.portal, cfg.lab_room
    require(lab.measured.gauge_center_to_center == p.rail.gauge, 'lab_room.measured.gauge_center_to_center',
            'does not match portal.rail.gauge used to derive cart_model.wheel.center_y')
    require(p.portal.post_inner_y.right < -p.rail.gauge / 2 < p.rail.gauge / 2 < p.portal.post_inner_y.left,
            'portal.portal.post_inner_y', 'posts must enclose the track')
    profile = p.rail.profile
    if profile is not None:
        require(profile.head_thickness + profile.foot_thickness < p.rail.height, 'portal.rail.profile', 'head and foot exceed rail height')
    require(cfg.fusion.lidar_online.corridor_z_floor_m < p.cart.height + p.envelope.vertical_tolerance,
            'fusion.lidar_online.corridor_z_floor_m', 'must be below the top of the corridor')


def validate_cart_model(cfg: Config) -> None:
    """Wheel profile segment and the materials every cart part needs."""
    rec = cfg.cart_model.reconstruction
    require(rec.tread_profile_segment < len(rec.wheel_profile) - 1, 'cart_model.reconstruction.tread_profile_segment',
            'outside the wheel profile')
    for name in get_args(MaterialName):
        require(name in rec.appearance.materials, f'cart_model.reconstruction.appearance.materials.{name}', 'missing')


def validate_lab_edits(cfg: Config) -> None:
    """Selection boxes of the 3DGS edits and the boxes excluded from the LiDAR room proxy."""
    lab = cfg.lab_room
    for edit_name in ('hollow_cart', 'background_cleanup'):
        edit = getattr(lab, edit_name)
        groups = {'boxes': edit.boxes}
        if edit_name == 'background_cleanup':
            groups['restored_for_display'] = edit.restored_for_display
        for name, boxes in groups.items():
            base = f'lab_room.{edit_name}.{name}'
            require(len({b.name for b in boxes}) == len(boxes), base, 'duplicate box name')
            for i, box in enumerate(boxes):
                require(all(a < b for a, b in zip(box.min, box.max)), f'{base}.{i}.max', 'must exceed min on each axis')
                if box.only_color is not None:
                    require(box.only_color in edit.colors, f'{base}.{i}.only_color', 'unknown colour filter')
    validate_room_unified(cfg)


def validate_room_unified(cfg: Config) -> None:
    """The unified room asset: its named groups are what hit classes and thermal rules select by."""
    ru = cfg.lab_room.room_unified
    require(PRIM_PATH.fullmatch(ru.root_prim) is not None, 'lab_room.room_unified.root_prim',
            f'invalid USD prim path {ru.root_prim!r}')
    seen: dict[str, str] = {}
    for group, meshes in ru.groups.items():
        for mesh in meshes:
            require('/' not in mesh, f'lab_room.room_unified.groups.{group}',
                    f'{mesh!r} must be a mesh name, not a path')
            require(mesh not in seen, f'lab_room.room_unified.groups.{group}',
                    f'{mesh!r} is already in group {seen.get(mesh)!r}; a mesh belongs to one group')
            seen[mesh] = group


def validate_asset_paths(cfg: Config) -> None:
    """Source-scan files and derived lab assets resolve inside their configured roots."""
    lab = cfg.lab_room
    source = cfg.resources.source_path(lab.source.dir, 'lab_room.source.dir')
    for name in ('scene', 'gaussians', 'cameras'):
        path = resolve_path(source, getattr(lab.source, name), f'lab_room.source.{name}')
        require(is_under(path, source), f'lab_room.source.{name}', 'must be inside the source scan directory')
    for name in ('cart_display', 'hollow_cart', 'background_cleanup'):
        asset = getattr(lab, name)
        if asset is not None:
            cfg.resources.lab_path(asset.output, f'lab_room.{name}.output')
    # The unified room mesh is committed, not generated, but lives in the same lab asset directory.
    cfg.resources.lab_path(lab.room_unified.source, 'lab_room.room_unified.source')
