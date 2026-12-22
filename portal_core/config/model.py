"""The validated project configuration: one typed section per config/*.yaml, the resource roots and the files read.

Config.as_dict() is the resolved, JSON-ready mapping recorded in manifests and sidecars; Config.hashes() records the
byte hash of the configuration files a run or a scene was produced from.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import get_type_hints

from portal_core.config.conversion import plain
from portal_core.provenance import file_sha256
from portal_core.config.resources import ResourceRoots, display_path
from portal_core.config.schema.capture import CaptureConfig
from portal_core.config.schema.cart_model import CartModelConfig
from portal_core.config.schema.cart_validation import CartValidationConfig
from portal_core.config.schema.evaluation import EvaluationConfig
from portal_core.config.schema.fusion import FusionConfig
from portal_core.config.schema.hit_classes import HitClassesConfig
from portal_core.config.schema.inspection import InspectionConfig
from portal_core.config.schema.lab_room import LabRoomConfig
from portal_core.config.schema.portal import PortalConfig
from portal_core.config.schema.presentation import PresentationConfig
from portal_core.config.schema.robot import RobotConfig
from portal_core.config.schema.runtime import RuntimeConfig
from portal_core.config.schema.scene import SceneConfig
from portal_core.config.schema.sensors import SensorsConfig
from portal_core.config.schema.sounds import SoundsConfig
from portal_core.config.schema.temperatures import TemperaturesConfig
from portal_core.config.schema.viewer import ViewerConfig


@dataclass(frozen=True)
class Config:
    portal: PortalConfig
    scene: SceneConfig
    sensors: SensorsConfig
    capture: CaptureConfig
    fusion: FusionConfig
    evaluation: EvaluationConfig
    hit_classes: HitClassesConfig
    cart_model: CartModelConfig
    lab_room: LabRoomConfig
    presentation: PresentationConfig
    cart_validation: CartValidationConfig
    viewer: ViewerConfig
    temperatures: TemperaturesConfig
    sounds: SoundsConfig
    robot: RobotConfig
    inspection: InspectionConfig
    runtime: RuntimeConfig
    resources: ResourceRoots
    files: Mapping[str, Path]

    def as_dict(self, *, resolve_paths: bool = True) -> dict:
        """Resolved, JSON-ready config for existing mapping consumers and manifests.

        resolve_paths=False keeps asset paths as written in YAML. Cache signatures of derived assets use that form,
        so they do not depend on where PORTAL_SIM_LAB_ASSETS_ROOT / PORTAL_SIM_SOURCE_SCAN_ROOT point.
        """
        cfg = {name: plain(getattr(self, name)) for name in section_types()}
        cfg['cart_model']['wheel']['center_y'] = self.portal.rail.gauge / 2
        # portal.scene was a compatibility view of cfg['scene'] for consumers outside the scene layer.
        # Its last reader (evaluation/m1_lidar.py) moved to cfg['scene']['output'] on 2026-12-20, so the
        # resolved mapping now matches the files: config/scene/portal.yaml has no scene key either.
        if not resolve_paths:
            return cfg
        for name in ('runs', 'output', 'lab_assets', 'source_scan'):
            cfg['runtime'][f'{name}_root'] = display_path(getattr(self.resources, name), self.resources.repo)
        lab = cfg['lab_room']
        lab['source']['dir'] = display_path(self.resources.source_path(lab['source']['dir'], 'lab_room.source.dir'),
                                            self.resources.repo)
        for name in ('cart_display', 'hollow_cart', 'background_cleanup'):
            if lab[name] is not None:
                lab[name]['output'] = display_path(self.resources.lab_path(lab[name]['output'], f'lab_room.{name}.output'),
                                                   self.resources.repo)
        # The unified room mesh is a committed asset, not a derived output, but it is resolved the same way.
        lab['room_unified']['source'] = display_path(
            self.resources.lab_path(lab['room_unified']['source'], 'lab_room.room_unified.source'), self.resources.repo)
        return cfg

    def hashes(self, *sections: str, length: int | None = None) -> dict[str, str]:
        """Byte hash of each named section's files; every section when none is named.

        A section split across files (config/sensors/, 2026-12-19) is hashed in full: asking for
        'sensors' returns sensors.yaml AND sensors.rgb, sensors.ptz and the rest. Naming only the parent
        would leave a manifest's config_sha16 unchanged when a device's own file was edited, which is
        exactly what the hash exists to catch.
        """
        if sections:
            names = tuple(self._expand(sections))
            if 'environment' in self.files:
                names += ('environment',)
        else:
            names = tuple(self.files)
        return {k: file_sha256(self.files[k], length=length) for k in names}

    def _expand(self, sections: tuple[str, ...]) -> list[str]:
        """Each named section plus the part files loaded under it, in a stable order."""
        out: list[str] = []
        for section in sections:
            matched = [key for key in sorted(self.files)
                       if key == section or key.startswith(f'{section}.')]
            # A misspelled name used to return nothing, so a manifest would quietly record one fewer
            # hash than the caller asked for -- the same class of silent gap this method exists to close.
            if not matched:
                raise KeyError(f'{section!r} is not a configuration section (have: {sorted(self.files)})')
            out.extend(k for k in matched if k not in out)
        return out


def section_types() -> dict:
    """Section name (= the YAML file's stem) -> its schema dataclass."""
    return {k: v for k, v in get_type_hints(Config).items() if k not in ('resources', 'files')}
