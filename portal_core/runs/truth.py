"""LiDAR truth: file names, hit labels and hit classes (audits B5, B6). No Isaac Sim imports.

Who may use it (docs/ENGINEERING_STANDARDS.md §4):
  - portal_core/runs/writer.py takes the truth file names from here (generation side, write only);
  - sim/ capture code uses the hit label constants when it labels returns;
  - evaluation/ and the allowlisted diagnostic tools/pointcloud_view.py read truth through it.
fusion/, backend/ and the observation readers (runs/reader.py, live/) never import it; tests/architecture/test_truth_isolation.py checks that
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
THERMAL_EVENTS_FILE = 'thermal_events.json'           # applied defects and per-prim true / apparent temperatures
SOUND_SOURCES_FILE = 'sound_sources.npz'                # t, and per source its position (portal frame) and level
SOUND_EVENTS_FILE = 'sound_events.json'                # synthesis method, sources and injected sound faults
THERMAL_INSTANCES_FILE = 'instances.json'              # truth/<thermal stream>/: mask index -> prim path


def thermal_mask_name(sim_t: float) -> str:
    """truth/<thermal stream>/<sim_t>.png: 16-bit instance index per pixel (0 = no prim), same name as the frame."""
    return f'{float(sim_t):020.9f}.png'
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


def cart_trajectory_path(run_dir: Path) -> Path:
    """truth/cart_trajectory.csv of a run."""
    return truth_dir(run_dir) / CART_TRAJECTORY_FILE


def load_cart_trajectory(run_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """(t_s, cart_x_m) of the commanded cart motion, as float64.

    Four modules under evaluation/ built this path and parsed this file themselves (2026-12-20), each
    with its own column assumptions; the file name was already declared here but had no reader. One
    reader means the column order is stated once, beside the constant that names the file.
    """
    path = cart_trajectory_path(run_dir)
    if not path.is_file():
        raise FileNotFoundError(f'truth trajectory not found: {path}')
    rows = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    # Two samples is the floor for every consumer: each one interpolates x(t) and finite-differences it
    # for a velocity, and neither is defined on a single row.
    if len(rows) < 2:
        raise ValueError(f'{path}: truth trajectory has fewer than 2 samples')
    return np.asarray(rows[:, 0], np.float64), np.asarray(rows[:, 1], np.float64)


def load_thermal_events(run_dir: Path) -> dict:
    """truth/thermal_events.json: applied defects and per-prim true / apparent temperatures."""
    return json.loads((truth_dir(run_dir) / THERMAL_EVENTS_FILE).read_text(encoding='utf-8'))


def is_raycast(label: str) -> bool:
    return label.endswith(RAYCAST_SUFFIX)


def _components(label: str) -> list[str]:
    """Prim path components of a hit label, with RAYCAST_SUFFIX removed."""
    path = label[: -len(RAYCAST_SUFFIX)] if label.endswith(RAYCAST_SUFFIX) else label
    return path.split('/')


def recorded_scene_paths(run_dir: Path) -> tuple[dict[str, str], str]:
    """Scene path convention a run was recorded with, and where it came from.

    Hit labels are prim paths of the stage at capture time, so they are classified with the recording's
    convention (manifest resolved_config.scene.paths), not the working tree's. Manifests written before
    scene.paths was recorded have no convention to go by: since 2026-12-18 (hit_classes.legacy_scene_paths
    removed with the unified-mesh migration) those runs classify every hit as `other`.
    """
    manifest = json.loads((Path(run_dir) / MANIFEST_FILE).read_text(encoding='utf-8'))
    resolved = manifest['resolved_config'] if 'resolved_config' in manifest else {}
    scene = resolved['scene'] if 'scene' in resolved else {}
    if 'paths' in scene:
        return dict(scene['paths']), 'manifest resolved_config.scene.paths'
    return {}, 'no scene.paths in the manifest (pre-P2 recording: every hit classifies as other)'


def recorded_sensor_ids(run_dir: Path) -> dict[str, list[str]]:
    """Sensor instance ids per stream kind, from the run's calibration frame ids (<frames.prefix>/<id>).

    Streams whose calibration records no frame_id (older recordings) contribute no id: classes bound to a sensor type
    then match nothing for them and their hits fall through to the generic classes (e.g. sensor housings)."""
    manifest = json.loads((Path(run_dir) / MANIFEST_FILE).read_text(encoding='utf-8'))
    calibration = manifest['calibration'] if 'calibration' in manifest else {}
    ids: dict[str, list[str]] = {}
    for stream, info in (manifest['streams'] if 'streams' in manifest else {}).items():
        entry = calibration[stream] if stream in calibration else {}
        if 'frame_id' in entry and 'kind' in info:
            ids.setdefault(info['kind'], []).append(entry['frame_id'].rsplit('/', 1)[-1])
    return ids


def sensor_ids_from_instances(instances) -> dict[str, list[str]]:
    """Same mapping from the resolved sensors.instances config (for stages built from the working tree)."""
    ids: dict[str, list[str]] = {}
    for inst in instances:
        ids.setdefault(inst['type'], []).append(inst['id'])
    return ids


class HitClasses:
    """config/fusion/hit_classes.yaml resolved against the scene path conventions (config/scene/scene.yaml paths)."""

    def __init__(self, config, scene_paths: Mapping[str, str], source: str = 'given scene paths', *,
                 sensor_ids: Mapping[str, list[str]] | None = None):
        """config: Config.hit_classes; scene_paths: scene.paths mapping the hit labels were recorded with;
        sensor_ids: instance ids per sensor type, needed by classes with sensor_type.

        For recorded runs use HitClasses.for_run(), which reads both from the run."""
        missing = [c.scene_path for c in config.prefixed if c.scene_path not in scene_paths]
        if missing:
            # A pre-P2 recording states no convention at all. Classifying it would mean guessing prim
            # paths it never recorded, so this raises instead; hit_classes.legacy_scene_paths, which used
            # to supply that guess, was removed on 2026-12-18 with the unified-mesh migration.
            raise KeyError(f'hit_classes.prefixed scene paths {missing} not defined by {source}')
        typed = [c.sensor_type for c in config.prefixed if c.sensor_type is not None]
        if typed and sensor_ids is None:
            raise KeyError(f'hit_classes.prefixed sensor types {typed} need sensor instance ids ({source})')
        self.unmapped, self.other, self.source = config.unmapped, config.other, source
        self.prefixed = tuple((self._prefixes(scene_paths[c.scene_path], c, sensor_ids), c) for c in config.prefixed)
        self.palette = [(v.name, tuple(v.rgb)) for v in config.viewer_palette]
        self._viewer_index = {name: i for i, (name, _) in enumerate(self.palette)}

    @staticmethod
    def _prefixes(root: str, cls, sensor_ids) -> tuple[str, ...]:
        if cls.sensor_type is None:
            return (root,)
        # One sensor subtree (or one child of it) per instance. The separators keep lidar_left from matching
        # lidar_left2 and body from matching body2; hit labels are '<path>' or '<path> [raycast]'.
        out = []
        for i in sensor_ids.get(cls.sensor_type, []):
            base = f'{root}/{i}/'
            out += [base] if cls.sensor_child is None else [f'{base}{cls.sensor_child}/', f'{base}{cls.sensor_child} ']
        return tuple(out)

    @classmethod
    def for_run(cls, config, run_dir: Path) -> HitClasses:
        """Classes for one recorded run, resolved with the path convention and sensor ids it was recorded with."""
        paths, source = recorded_scene_paths(run_dir)
        return cls(config, paths, f'{source} of {Path(run_dir).name}', sensor_ids=recorded_sensor_ids(run_dir))

    def _bound(self, scene_path: str):
        for _, cls in self.prefixed:
            if cls.scene_path == scene_path and cls.sensor_type is None and cls.suffixes is None:
                return cls
        raise KeyError(f"hit_classes.prefixed has no class with scene_path {scene_path!r}")

    def of(self, label: str):
        if label.startswith(UNMAPPED_MARKER):
            return self.unmapped
        for prefixes, cls in self.prefixed:
            if not (label.startswith(prefixes) or (cls.sensor_child is not None and f'{label} '.startswith(prefixes))):
                continue
            # A class with suffixes covers only the named meshes of that subtree. Their depth below the
            # scene path is the asset's own business (the unified room nests them as '<root>/Cube_016/Mesh'),
            # so match a whole path component rather than a fixed prefix.
            if cls.suffixes is not None and not (set(_components(label)) & set(cls.suffixes)):
                continue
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
