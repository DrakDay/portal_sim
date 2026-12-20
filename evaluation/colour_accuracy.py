"""Deterministic offline voxel colour evaluation. This module alone reads run truth.

python evaluation/colour_accuracy.py --run <recording> --fusion <replay output>
    --reference <export_colour_reference.npz> --output-root <isolated directory>
"""
from __future__ import annotations

import argparse
import csv
import html
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core.colour import linear_to_srgb, srgb_to_linear
from portal_core.config import load_config
from portal_core.provenance import file_sha256
from portal_core.runs.truth import cart_trajectory_path


def closest_on_triangles(point, triangles):
    """Exact closest point and barycentrics for one point against nondegenerate triangles."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    ab, ac, ap = b - a, c - a, point - a
    dot = lambda x, y: np.einsum('ij,ij->i', x, y)
    d00, d01, d11 = dot(ab, ab), dot(ab, ac), dot(ac, ac)
    d20, d21 = dot(ap, ab), dot(ap, ac)
    denom = d00 * d11 - d01 * d01
    v, w = (d11 * d20 - d01 * d21) / denom, (d00 * d21 - d01 * d20) / denom
    bary = np.column_stack([1 - v - w, v, w])
    projected = a + v[:, None] * ab + w[:, None] * ac
    dist2 = np.sum((projected - point) ** 2, axis=1)
    dist2[(bary < 0).any(axis=1)] = np.inf
    for i, j in ((0, 1), (1, 2), (2, 0)):
        edge = triangles[:, j] - triangles[:, i]
        t = np.clip(dot(point - triangles[:, i], edge) / dot(edge, edge), 0, 1)
        q = triangles[:, i] + t[:, None] * edge
        d = np.sum((q - point) ** 2, axis=1)
        keep = d < dist2
        dist2[keep] = d[keep]
        bary[keep] = 0
        bary[keep, i], bary[keep, j] = 1 - t[keep], t[keep]
    return dist2, bary


def nearest_surface(points, triangles, batch_size):
    """Exact nearest triangle, accelerated by conservative centroid bounding spheres.

    Stable ties use export triangle order. No random surface sampling or ICP alignment.
    """
    triangles = np.asarray(triangles, float)
    valid = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                    triangles[:, 2] - triangles[:, 0]), axis=1) > 0
    ids = np.flatnonzero(valid)
    if not len(ids):
        raise ValueError('reference contains no nondegenerate triangles')
    tri = triangles[ids]
    centers = tri.mean(axis=1)
    radius = np.linalg.norm(tri - centers[:, None], axis=2).max(axis=1)
    tree = cKDTree(centers)
    distances, chosen, weights = [], [], []
    for start in range(0, len(points), batch_size):
        chunk = points[start:start + batch_size]
        upper, _ = tree.query(chunk)
        candidates = tree.query_ball_point(chunk, np.nextafter(upper + radius.max(), np.inf))
        for point, bound, cand in zip(chunk, upper, candidates):
            cand = np.asarray(sorted(cand), int)
            lower = np.linalg.norm(centers[cand] - point, axis=1) - radius[cand]
            cand = cand[lower <= np.nextafter(bound, np.inf)]
            d, bary = closest_on_triangles(point, tri[cand])
            best = int(np.argmin(d))
            distances.append(np.sqrt(d[best]))
            chosen.append(ids[cand[best]])
            weights.append(bary[best])
    return np.asarray(distances), np.asarray(chosen, int), np.asarray(weights).reshape(-1, 3)


def reference_colours(reference, triangles, bary):
    """Bilinear, clamp-to-edge texture sampling in linear light; constants already linear."""
    mats = reference['materials'][triangles]
    linear = reference['linear_colours'][mats].copy()
    uv = np.einsum('ni,nij->nj', bary, reference['uv'][triangles])
    for mid in np.unique(mats):
        key = f'texture_{mid}'
        if key not in reference:
            continue
        mask = mats == mid
        image = srgb_to_linear(reference[key] / 255.)
        h, w = image.shape[:2]
        x = np.clip(uv[mask, 0] * w - 0.5, 0, w - 1)
        y = np.clip((1 - uv[mask, 1]) * h - 0.5, 0, h - 1)
        x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
        x1, y1 = np.minimum(x0 + 1, w - 1), np.minimum(y0 + 1, h - 1)
        wx, wy = (x - x0)[:, None], (y - y0)[:, None]
        linear[mask] = ((1-wy) * ((1-wx)*image[y0, x0] + wx*image[y0, x1])
                        + wy * ((1-wx)*image[y1, x0] + wx*image[y1, x1]))
    return linear_to_srgb(linear) * 255


def score(rgb, reference_rgb, coloured, matched, config):
    """Equal weight per exported voxel, never per observation. Empty scores are null."""
    rgb, reference_rgb = np.asarray(rgb, float), np.asarray(reference_rgb, float)
    coloured, matched = np.asarray(coloured, bool), np.asarray(matched, bool)
    if rgb.shape != reference_rgb.shape or rgb.shape != (len(coloured), 3) or matched.shape != coloured.shape:
        raise ValueError('colour arrays and masks must have aligned rows')
    if (not np.isfinite(rgb).all() or not np.isfinite(reference_rgb).all()
            or (rgb < 0).any() or (rgb > 255).any() or (reference_rgb < 0).any() or (reference_rgb > 255).any()):
        raise ValueError('RGB values must be finite and in 0..255')
    selected = coloured & matched
    a, b = rgb[selected], reference_rgb[selected]
    errors = np.sqrt(np.mean((a - b) ** 2, axis=1))
    la, lb = srgb_to_linear(a / 255), srgb_to_linear(b / 255)
    na, nb = np.linalg.norm(la, axis=1), np.linalg.norm(lb, axis=1)
    valid = (na >= config.dark_linear_norm) & (nb >= config.dark_linear_norm)
    cosine = np.sum(la[valid] * lb[valid], axis=1) / (na[valid] * nb[valid])
    angles = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
    return dict(voxels=len(rgb), coloured=int(coloured.sum()), matched=int(matched.sum()),
                scored=int(selected.sum()), coverage=float(coloured.mean()) if len(rgb) else None,
                matched_coverage=float(selected.sum() / matched.sum()) if matched.any() else None,
                rgb_rmse=float(np.sqrt(np.mean(errors ** 2))) if len(errors) else None,
                rgb_gross_fraction=float(np.mean(errors > config.gross_rgb_rmse)) if len(errors) else None,
                chroma_scored=int(valid.sum()), chroma_dark_excluded=int((~valid).sum()),
                chroma_angle_mean_deg=float(angles.mean()) if len(angles) else None,
                chroma_gross_fraction=float(np.mean(angles > config.gross_chroma_angle_deg)) if len(angles) else None)


def truth_alignment(trajectory, scans):
    """Anchor only at first accumulation; later motion drift remains visible in geometry residuals."""
    with trajectory.open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    times = np.asarray([float(r['t']) for r in rows], dtype=np.float64)
    x = np.asarray([float(r['cart_x']) for r in rows])
    if not len(times) or not np.isfinite(times).all() or not np.isfinite(x).all() or (np.diff(times) <= 0).any():
        raise ValueError(f'{trajectory}: expected finite, strictly increasing truth times')
    first = next((s for s in scans if s['new_accumulated'] > 0), None)
    if first is None:
        raise ValueError('no accumulated scan to establish cart-frame anchor')
    t, displacement = first['track_t'], first['track_displacement']
    if t is None or displacement is None or not times[0] <= t <= times[-1]:
        raise ValueError('fusion anchor is missing or outside the truth trajectory')
    offset = float(np.interp(t, times, x) - displacement)
    return dict(t=float(t), x_offset_m=offset, method='first accumulated track: truth_x(track_t) - track_displacement')


def evaluate(run, fusion, reference_path, cfg):
    results = json.loads((fusion / 'results.json').read_text(encoding='utf-8'))
    manifest = json.loads((run / 'manifest.json').read_text(encoding='utf-8'))
    if results['summary']['pass_id'] != manifest['pass_id']:
        raise ValueError('run/fusion pass_id mismatch')
    if manifest['plan']['defects']:
        raise ValueError('frozen reference does not support per-run defect geometry overrides')
    trajectory = cart_trajectory_path(run)
    anchor = truth_alignment(trajectory, results['scans'])
    config = cfg.evaluation.colour_accuracy
    with np.load(fusion / 'cart_cloud_rgb.npz', allow_pickle=False) as cloud, np.load(reference_path, allow_pickle=False) as ref:
        metadata = json.loads(str(ref['metadata']))
        recorded_hash = manifest['scene']['cart_asset_sha16']
        if not recorded_hash or not metadata['asset_sha256'].startswith(recorded_hash):
            raise ValueError('reference cart asset hash differs from the recording')
        points = cloud['rows'][:, :3].copy()
        points[:, 0] -= anchor['x_offset_m']
        if not np.isfinite(points).all():
            raise ValueError('nonfinite voxel coordinates')
        distance, triangle, bary = nearest_surface(points, ref['triangles'], config.query_batch_size)
        expected = reference_colours(ref, triangle, bary)
        matched = distance <= config.surface_max_distance_m
        rgb, coloured = cloud['rgb'], cloud['coloured']
        if not np.array_equal(coloured, cloud['count'] > 0):
            raise ValueError('coloured mask disagrees with colour observation count')
        parts = ref['parts'][triangle]
        total = score(rgb, expected, coloured, matched, config)
        by_part = {str(p): score(rgb[parts == p], expected[parts == p], coloured[parts == p], matched[parts == p], config)
                   for p in np.unique(ref['parts'])}
    cameras = {s: 0 for s, stream in manifest['streams'].items() if stream['kind'] == 'rgb'}
    for scan in results['scans']:
        if scan.get('colour'):
            for camera, count in scan['colour']['per_camera'].items():
                cameras[camera] += count
    count = sum(cameras.values())
    return dict(pass_id=manifest['pass_id'], source='offline replay of recorded simulation; not hardware',
                reference=metadata, alignment=anchor, total=total, parts=by_part,
                geometry=dict(unmatched=int((~matched).sum()), mean_distance_m=float(distance.mean()) if len(distance) else None),
                per_camera={k: dict(selected_observations=v, share=v/count if count else None) for k, v in cameras.items()},
                camera_limit='Observation counts only; weighted mode counts winning camera, not mixture weights. Per-part/voxel attribution unavailable.',
                thresholds=cfg.as_dict()['evaluation']['colour_accuracy'],
                fusion_config=results['resolved_config'], rgb_source=results['summary']['rgb_colour']['source'],
                background=results['summary']['background'], recording_scene=manifest['scene'],
                # rglob, not glob: glob('*.py') covered only the five top-level modules and missed the 18
                # under fusion/rgb/, fusion/lidar/ and fusion/compute/ -- including fusion/rgb/colouring.py,
                # the code that produces the very colours this report measures (2026-12-20).
                code_sha256={str(p.relative_to(ROOT)): file_sha256(p) for p in
                             [Path(__file__), ROOT/'tools/export_colour_reference.py', ROOT/'tools/run_fusion.py',
                              *sorted((ROOT/'fusion').rglob('*.py'))]},
                input_sha256={str(p.resolve()): file_sha256(p) for p in
                              [run/'manifest.json', trajectory, fusion/'cart_cloud_rgb.npz', fusion/'results.json', reference_path]},
                evaluation_config_sha256=cfg.hashes('evaluation'))


def report_html(report):
    """Self-contained, deterministic SVG bars and exact per-part table."""
    rows = [('ALL', report['total']), *report['parts'].items()]
    body = []
    for name, row in rows:
        error = row['rgb_rmse']
        bar = '' if error is None else f'<svg width="255" height="14"><rect width="{error:.4f}" height="14" fill="#307bb5"/></svg>'
        val = lambda k: 'n/a' if row[k] is None else f'{row[k]:.4f}'
        body.append(f'<tr><td>{html.escape(name)}</td><td>{row["voxels"]}</td><td>{row["matched"]}</td><td>{row["scored"]}</td>'
                    f'<td>{val("coverage")}</td><td>{val("rgb_rmse")} {bar}</td><td>{val("rgb_gross_fraction")}</td>'
                    f'<td>{val("chroma_angle_mean_deg")}</td><td>{val("chroma_gross_fraction")}</td></tr>')
    return ('<!doctype html><meta charset="utf-8"><title>Colour accuracy</title>'
            '<style>body{font:14px system-ui;margin:30px}td,th{padding:6px;text-align:left;border-bottom:1px solid #ddd}svg{vertical-align:middle}</style>'
            f'<h1>{html.escape(report["pass_id"])}: colour accuracy baseline</h1>'
            '<p>Offline recorded simulation. Reference: frozen USD diffuse albedo, including baked texture shading; not lit appearance. '
            'Raw error is sRGB RMSE (0–255). Linear RGB angular error removes scalar exposure, not specular or coloured lighting. '
            'Coverage is coloured/all exported voxels; errors use only coloured voxels within the geometry gate. '
            'Parts outside the gate are nearest-part assignments only. Bars use the common 0–255 scale.</p>'
            '<table><tr><th>Part</th><th>Voxels</th><th>Matched</th><th>Scored</th><th>Coverage</th><th>RGB RMSE</th><th>Gross RGB fraction</th><th>Chroma degrees</th><th>Gross chroma fraction</th></tr>'
            + ''.join(body) + '</table><h2>Protocol, cameras and provenance</h2><pre>'
            + html.escape(json.dumps({k:v for k,v in report.items() if k != 'parts'}, indent=2)) + '</pre>')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', required=True, type=Path)
    ap.add_argument('--fusion', required=True, type=Path)
    ap.add_argument('--reference', required=True, type=Path)
    ap.add_argument('--output-root', required=True)
    args = ap.parse_args()
    cfg = load_config(overrides={'runtime': {'output_root': args.output_root}})
    output = cfg.resources.result_dir(args.run.name, 'evaluation_colour')
    # A typo must never write reports into a source recording.
    if output.resolve().is_relative_to(args.run.resolve()):
        raise ValueError('output must be outside the source recording')
    report = evaluate(args.run, args.fusion, args.reference, cfg)
    output.mkdir(parents=True, exist_ok=True)
    cfg.resources.writable(output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    cfg.resources.writable(output/'report.html').write_text(report_html(report), encoding='utf-8')
    print(json.dumps(report['total'], sort_keys=True))


if __name__ == '__main__':
    main()
