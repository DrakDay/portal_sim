"""config/fusion/hit_classes.yaml: LiDAR hit classes by prim path (truth labelling, diagnostic viewer palette)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds


Rgb8 = tuple[Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)]]


@dataclass(frozen=True)
class HitClass:
    label: Annotated[str, 'nonempty']          # evaluation label (evaluation/m1_lidar.py report)
    viewer: Annotated[str, 'nonempty']         # viewer_palette entry (tools/pointcloud_view.py)


@dataclass(frozen=True)
class PrefixedHitClass(HitClass):
    scene_path: Annotated[str, 'identifier']   # key of scene.paths; its prim path is the class prefix
    # Instead: one prefix <scene path>/<id>/ per recorded instance of this sensor type (ids from the run's calibration).
    sensor_type: Literal['lidar'] | None = None
    # With sensor_type: only this child prim of each instance (e.g. the scene's housing 'body'); None = whole subtree.
    sensor_child: Annotated[str, 'identifier'] | None = None
    # Narrows the class to named meshes inside the subtree: a hit matches when any element equals a path
    # component below the scene path. Needed since 2026-12-18, when the rails and the portal frame stopped
    # being subtrees of their own and became named meshes of the unified room asset. A class with suffixes
    # must precede the plain class on the same scene_path, which would otherwise swallow its hits.
    suffixes: tuple[Annotated[str, 'nonempty'], ...] | None = None


@dataclass(frozen=True)
class ViewerHitClass:
    name: Annotated[str, 'nonempty']
    rgb: Rgb8


@dataclass(frozen=True)
class HitClassesConfig:
    """Truth hit classes (portal_core/runs/truth.py): evaluation and offline diagnostics only, never fusion."""

    unmapped: HitClass
    prefixed: Annotated[tuple[PrefixedHitClass, ...], 'nonempty']
    other: HitClass
    viewer_palette: Annotated[tuple[ViewerHitClass, ...], 'nonempty']
    # 2026-12-18: legacy_scene_paths removed with the unified-mesh migration. Recordings whose manifest
    # predates P2 (no resolved_config.scene.paths) now classify every hit as `other`.
