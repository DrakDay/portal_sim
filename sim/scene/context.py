"""Build inputs resolved before Isaac Sim starts: configuration, output paths, path conventions. Pure."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from portal_core.config import Config, load_scene_calibration, relative_asset_path
from sim.usd_paths import ScenePaths

# Config sections recorded in the scene layer and sidecar (portal_sim:config_sha256).
SCENE_CONFIG_SECTIONS = ('portal', 'scene', 'sensors', 'cart_model', 'lab_room', 'presentation')


@dataclass(frozen=True)
class SceneContext:
    root: Path
    config: Config
    cfg: dict              # resolved mapping (Config.as_dict()); asset paths follow the configured roots
    lab_yaml: dict         # lab_room with paths as written in YAML (cache signatures of derived assets)
    calibration: dict      # config/scene_calibration.json sensors
    paths: ScenePaths
    out: Path              # scene USD
    rebuild_cart: bool
    rebuild_gs: bool

    @property
    def resources(self):
        return self.config.resources

    @property
    def portal(self) -> dict:
        return self.cfg['portal']

    @property
    def scene(self) -> dict:
        return self.cfg['scene']

    @property
    def sensors(self) -> dict:
        return self.cfg['sensors']

    @property
    def cart_model(self) -> dict:
        return self.cfg['cart_model']

    @property
    def lab(self) -> dict:
        return self.cfg['lab_room']

    @property
    def colors(self) -> dict:
        return self.cfg['scene']['display_colors']

    @property
    def cart_asset(self) -> Path:
        return self.root / self.cfg['portal']['cart']['asset']

    def rel(self, target: Path) -> str:
        """Asset path as referenced from the scene layer."""
        return relative_asset_path(target, self.out.parent)


def make_context(root: Path, config: Config, *, rebuild_cart: bool = False, rebuild_gs: bool = False) -> SceneContext:
    """Validate every output location and the calibration baseline; raises before any runtime starts."""
    cfg = config.as_dict()
    out = config.resources.writable(cfg['scene']['output'])
    config.resources.writable(out.with_suffix('.json'))
    if rebuild_cart:
        config.resources.writable(cfg['portal']['cart']['asset'])
    return SceneContext(root=root, config=config, cfg=cfg, lab_yaml=config.as_dict(resolve_paths=False)['lab_room'],
                        calibration=load_scene_calibration(root), paths=ScenePaths.from_config(cfg['scene']['paths']),
                        out=out, rebuild_cart=rebuild_cart, rebuild_gs=rebuild_gs)
