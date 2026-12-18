"""Cache signatures for derived lab assets. These functions need no USD runtime."""
from __future__ import annotations

from pathlib import Path


def _repo_path(root: Path, value: str) -> Path:
    path = root / value
    return path.relative_to(root) if path.is_relative_to(root) else path


def gaussian_source(root: Path, lab: dict) -> str:
    """Source splat as recorded in sidecars. lab must hold YAML paths (Config.as_dict(resolve_paths=False))."""
    return _repo_path(root, str(Path(lab['source']['dir']) / lab['source']['gaussians'])).as_posix()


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
