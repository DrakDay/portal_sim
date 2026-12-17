"""Cache signatures for derived lab assets. These functions need no USD runtime."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path


def _repo_path(root: Path, value: str) -> Path:
    path = root / value
    return path.relative_to(root) if path.is_relative_to(root) else path


def gaussian_source(root: Path, lab: dict) -> str:
    """Source splat as recorded in sidecars. lab must hold YAML paths (Config.as_dict(resolve_paths=False))."""
    return _repo_path(root, str(Path(lab['source']['dir']) / lab['source']['gaussians'])).as_posix()


def room_proxy_source(root: Path, lab: dict) -> str:
    """Cleaned splat as recorded in the room proxy tag. POSIX separators since 2026-12-17: the tag is part of the
    tracked sidecar, so it must not depend on the machine that wrote it. The change makes the recorded signature
    differ once, and the proxy mesh is regenerated on the next scene build."""
    return _repo_path(root, lab['background_cleanup']['output']).as_posix()


def sidecar_boxes(boxes: list[dict]) -> list[dict]:
    """Omit empty selectors to keep signatures compatible with existing assets."""
    return [{k: v for k, v in box.items() if v or k not in ('only_color', 'keep_y_bands')} for box in boxes]


def gaussian_signatures(lab: dict, source: str, source_sha256: str, cart_origin: list[float]) -> dict:
    hollow = lab['hollow_cart']
    expected = {kind: dict(source=source, source_sha256=source_sha256, kind=kind,
                           hollow_cart=sidecar_boxes(hollow['boxes']), colors=hollow['colors'],
                           cart_origin_in_room=cart_origin if kind == 'cart_only' else None)
                for kind in ('hollow', 'cart_only', 'cleaned')}
    cleanup = lab['background_cleanup']
    expected['cleaned']['background_cleanup'] = dict(
        cleanup, boxes=sidecar_boxes(cleanup['boxes']), restored_for_display=sidecar_boxes(cleanup['restored_for_display']))
    expected['cleaned']['cleanup_algorithm_version'] = 1
    return expected


def room_proxy_signature(lab: dict, source: str, source_size: int, source_mtime: int) -> tuple[dict, str]:
    cfg = lab['lidar_room_proxy']
    boxes = {box['name']: box for box in sidecar_boxes(lab['background_cleanup']['restored_for_display'])}
    signature = dict(source=source, source_size=source_size, source_mtime=source_mtime, params=cfg,
                     boxes={name: boxes[name] for name in cfg['exclude_boxes']}, registration=lab['registration'], version=2)
    return signature, hashlib.sha256(json.dumps(signature, sort_keys=True).encode()).hexdigest()


def collision_mesh_signature(lab: dict, robot: dict, source: str, source_size: int, source_mtime: int,
                             ground_z: float) -> tuple[dict, str]:
    """Robot collision mesh. Depends on the splat source, the mesh parameters, the measured portal and registration
    (the posts and beam are generated from them), ground_z (the floor plane) and the scenario obstacles."""
    cfg = robot['physics']['collision_mesh']
    boxes = {box['name']: box for box in sidecar_boxes(lab['background_cleanup']['restored_for_display'])}
    signature = dict(source=source, source_size=source_size, source_mtime=source_mtime, params=cfg,
                     boxes={name: boxes[name] for name in cfg['exclude_boxes']}, registration=lab['registration'],
                     measured_portal=lab['measured']['portal'], ground_z=ground_z,
                     obstacles=robot['scenario']['obstacles'], version=1)
    return signature, hashlib.sha256(json.dumps(signature, sort_keys=True).encode()).hexdigest()
