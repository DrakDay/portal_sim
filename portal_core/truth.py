"""LiDAR truth: file names, hit labels and hit classes (audits B5, B6). No Isaac Sim imports.

Who may use it (docs/ENGINEERING_STANDARDS.md §4):
  - portal_core/writer.py takes the truth file names from here (generation side, write only);
  - sim/ capture code uses the hit label constants when it labels returns;
  - evaluation/ and the allowlisted diagnostic tools/pointcloud_view.py read truth through it.
fusion/, gateway/ and the observation readers (run_io, live) never import it; tests/test_boundaries.py checks that
importing them does not load this module.
"""
from __future__ import annotations

import json
from collections.abc import Iterable, Mapping
from pathlib import Path

import numpy as np

TRUTH_DIR = 'truth'
MANIFEST_FILE = 'manifest.json'
HIT_PRIMS_FILE = 'lidar_hit_prims.json'                 # {index: hit label}
CART_TRAJECTORY_FILE = 'cart_trajectory.csv'
# Hit labels: a prim path, a prim path + RAYCAST_SUFFIX (3DGS return re-cast against meshes), or a label starting with
# UNMAPPED_MARKER for returns RTX could not map to a prim (3DGS particles).
UNMAPPED_MARKER = '<'
UNMAPPED_HIT = '<unmapped: 3DGS or non-prim>'
RAYCAST_SUFFIX = ' [raycast]'


def hits_name(stream: str, t_start: float) -> str:
    """Per-scan hit index file (uint16 into HIT_PRIMS_FILE, same order as the scan's points)."""
    return f'{stream}_hits_{t_start:010.6f}.npy'


def truth_dir(run_dir: Path) -> Path:
    return Path(run_dir) / TRUTH_DIR


def has_hit_prims(run_dir: Path) -> bool:
    return (truth_dir(run_dir) / HIT_PRIMS_FILE).exists()


def hit_prim_table(run_dir: Path) -> list[str]:
    """Hit labels by index."""
    prims = json.loads((truth_dir(run_dir) / HIT_PRIMS_FILE).read_text(encoding='utf-8'))
    return [prims[str(i)] for i in range(len(prims))]


def load_hits(run_dir: Path, stream: str, t_start: float) -> np.ndarray:
    return np.load(truth_dir(run_dir) / hits_name(stream, t_start))


def is_raycast(label: str) -> bool:
    return label.endswith(RAYCAST_SUFFIX)


def recorded_scene_paths(run_dir: Path, legacy: Mapping[str, str]) -> tuple[dict[str, str], str]:
    """Scene path convention a run was recorded with, and where it came from.

    Hit labels are prim paths of the stage at capture time, so they are classified with the recording's convention
    (manifest resolved_config.scene.paths), not the working tree's. Manifests written before scene.paths was recorded
    (no resolved_config or no scene.paths in it) use legacy (config hit_classes.legacy_scene_paths).
    """
    manifest = json.loads((Path(run_dir) / MANIFEST_FILE).read_text(encoding='utf-8'))
    resolved = manifest['resolved_config'] if 'resolved_config' in manifest else {}
    scene = resolved['scene'] if 'scene' in resolved else {}
    if 'paths' in scene:
        return dict(scene['paths']), 'manifest resolved_config.scene.paths'
    return dict(legacy), 'hit_classes.legacy_scene_paths (manifest records no scene.paths)'


class HitClasses:
    """config/hit_classes.yaml resolved against the scene path conventions (config/scene.yaml paths)."""

    def __init__(self, config, scene_paths: Mapping[str, str], source: str = 'given scene paths'):
        """config: Config.hit_classes; scene_paths: scene.paths mapping the hit labels were recorded with.

        For recorded runs use HitClasses.for_run(), which reads that convention from the run."""
        missing = [c.scene_path for c in config.prefixed if c.scene_path not in scene_paths]
        if missing:
            raise KeyError(f'hit_classes.prefixed scene paths {missing} not defined by {source}')
        self.unmapped, self.other, self.source = config.unmapped, config.other, source
        self.prefixed = tuple((scene_paths[c.scene_path], c) for c in config.prefixed)
        self.palette = [(v.name, tuple(v.rgb)) for v in config.viewer_palette]
        self._viewer_index = {name: i for i, (name, _) in enumerate(self.palette)}

    @classmethod
    def for_run(cls, config, run_dir: Path) -> HitClasses:
        """Classes for one recorded run, resolved with the path convention it was recorded with."""
        paths, source = recorded_scene_paths(run_dir, config.legacy_scene_paths)
        return cls(config, paths, f'{source} of {Path(run_dir).name}')

    def _bound(self, scene_path: str):
        for _, cls in self.prefixed:
            if cls.scene_path == scene_path:
                return cls
        raise KeyError(f"hit_classes.prefixed has no class with scene_path {scene_path!r}")

    def of(self, label: str):
        if label.startswith(UNMAPPED_MARKER):
            return self.unmapped
        for prefix, cls in self.prefixed:
            if label.startswith(prefix):
                return cls
        return self.other

    def label(self, hit: str) -> str:
        """Evaluation class label of one hit label."""
        return self.of(hit).label

    def viewer_index(self, hit: str) -> int:
        """Index into palette for the viewer colouring."""
        return self._viewer_index[self.of(hit).viewer]

    def labels(self, table: Iterable[str]) -> np.ndarray:
        return np.array([self.label(h) for h in table], dtype=object)

    def viewer_indices(self, table: Iterable[str]) -> np.ndarray:
        return np.array([self.viewer_index(h) for h in table], np.uint8)

    def viewer_index_of_scene_path(self, scene_path: str) -> int:
        """Viewer class of the prefixed class bound to scene.paths.<scene_path> (e.g. a fused cart-only cloud)."""
        return self._viewer_index[self._bound(scene_path).viewer]

    def class_label_of_scene_path(self, scene_path: str) -> str:
        return self._bound(scene_path).label
