"""Build inputs resolved before Isaac Sim starts: configuration, output paths, path conventions. Pure."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from portal_core.config import Config, relative_asset_path
from portal_core.calibration.scene_baseline import load_scene_calibration
from portal_core.config.schema.runtime import RuntimeConfig
from sim.scene_builder.authoring.prim_paths import ScenePaths

# Config sections recorded in the scene layer and sidecar (portal_sim:config_sha256).
SCENE_CONFIG_SECTIONS = ('portal', 'scene', 'sensors', 'cart_model', 'lab_room', 'presentation', 'robot')


@dataclass(frozen=True)
class SceneContext:
    root: Path
    config: Config
    cfg: dict              # resolved mapping (Config.as_dict()); asset paths follow the configured roots
    lab_yaml: dict         # lab_room with paths as written in YAML (cache signatures of derived assets)
    calibration: dict      # config/scene/scene_calibration.json sensors
    paths: ScenePaths
    out: Path              # scene USD
    rebuild_cart: bool
    rebuild_gs: bool
    references: list = field(default_factory=list)   # every asset path written into the scene layer (sidecar)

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
    def robot(self) -> dict:
        return self.cfg['robot']

    @property
    def colors(self) -> dict:
        return self.cfg['scene']['display_colors']

    @property
    def cart_asset(self) -> Path:
        return self.root / self.cfg['portal']['cart']['asset']

    @property
    def in_repo(self) -> bool:
        """The scene file is the repository's own (tracked) asset, not a private build elsewhere."""
        return self.out.resolve().is_relative_to(self.root.resolve())

    def logical(self, target: Path) -> Path:
        """Repository-default location of an environment asset (assets/environments/...), whatever
        directory PORTAL_SIM_SOURCE_SCAN_ROOT / PORTAL_SIM_LAB_ASSETS_ROOT resolve to on this machine. Scene files
        inside the repository reference that location, so the tracked assets carry no machine-specific path; the
        stage resolves it at load time relative to the scene file in the checkout."""
        target = Path(target).resolve()
        for base, default in ((self.resources.source_scan, RuntimeConfig.source_scan_root),
                              (self.resources.lab_assets, RuntimeConfig.lab_assets_root)):
            if target.is_relative_to(base):
                return self.root / default / target.relative_to(base)
        return target

    def rel(self, target: Path) -> str:
        """Asset path as referenced from the scene layer (recorded in self.references)."""
        path = relative_asset_path(self.logical(target) if self.in_repo else Path(target), self.out.parent)
        self.references.append(path)
        return path

    def portable_cfg(self) -> dict:
        """Config recorded in a tracked sidecar: asset roots and lab paths as configured (repository-relative), not
        resolved to this machine's directories."""
        import copy
        cfg = copy.deepcopy(self.cfg)
        if not self.in_repo:
            return cfg
        plain = self.config.as_dict(resolve_paths=False)
        # Source scans and lab assets: their repository-default locations, which the scene layer references.
        cfg['runtime']['source_scan_root'] = RuntimeConfig.source_scan_root
        cfg['runtime']['lab_assets_root'] = RuntimeConfig.lab_assets_root
        for key in ('runs_root', 'output_root'):            # build-time output roots: recorded only when portable
            value = plain['runtime'][key]
            cfg['runtime'][key] = value if not (Path(value).is_absolute() or Path(value).anchor) else '<outside repository>'
        cfg['lab_room'] = plain['lab_room']
        # portal.scene (a duplicate of cfg['scene']) was dropped on 2026-12-20 with its last reader. The
        # sidecar therefore no longer carries the section twice; `scene` itself is unchanged, so what a
        # scene was built from is still fully recorded.
        return cfg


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
