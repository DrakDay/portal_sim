"""Deterministic offline voxel colour evaluation. This module alone reads run truth.

python evaluation/colour_accuracy.py --run <recording> --fusion <replay output>
    --reference <export_colour_reference.npz> --output-root <isolated directory>
"""
from __future__ import annotations

import argparse
import html
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from evaluation.surface_match import nearest_surface, reference_colours, truth_alignment
from portal_core.colour import srgb_to_linear
from portal_core.config import load_config
from portal_core.config.cli import add_output_root, output_root_overrides
from portal_core.provenance import file_sha256
from portal_core.runs.truth import cart_trajectory_path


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
    add_output_root(ap, required=True)
    args = ap.parse_args()
    cfg = load_config(overrides=output_root_overrides(args.output_root))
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
