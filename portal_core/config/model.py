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
from portal_core.config.schema.lab_room import LabRoomConfig
from portal_core.config.schema.portal import PortalConfig
from portal_core.config.schema.presentation import PresentationConfig
from portal_core.config.schema.robot import RobotConfig
from portal_core.config.schema.runtime import RuntimeConfig
from portal_core.config.schema.scene import SceneConfig
from portal_core.config.schema.sensors import SensorsConfig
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
    robot: RobotConfig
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
        # Compatibility view for consumers outside the scene layer that still read portal.scene (evaluation/m1_lidar.py);
        # remove with their P3 migration. config/scene/portal.yaml itself has no scene key.
        cfg['portal']['scene'] = cfg['scene']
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
        names = (*sections, 'environment') if sections and 'environment' in self.files else sections or tuple(self.files)
        return {k: file_sha256(self.files[k], length=length) for k in names}


def section_types() -> dict:
    """Section name (= the YAML file's stem) -> its schema dataclass."""
    return {k: v for k, v in get_type_hints(Config).items() if k not in ('resources', 'files')}
