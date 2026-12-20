"""The backend relays and the frontend renders: neither computes fusion results, reads truth or reaches
outside the local machine.
"""
from __future__ import annotations

import ast
import re
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import ISAAC_PREFIXES, imported_modules


class GatewayBoundaryTests(unittest.TestCase):
    def test_gateway_and_viewer_never_name_truth_or_the_python_server(self):
        """backend/ reads observations only (PROJECT_STRUCTURE §1); the frontend talks only to the backend."""
        offenders = []
        for p in sorted((ROOT / 'backend').rglob('*.py')) + sorted((ROOT / 'frontend').rglob('*')):
            if not p.is_file() or '__pycache__' in p.parts:
                continue
            text = p.read_text(encoding='utf-8')
            for needle in ('truth/', 'labels.json', 'portal_core.runs.truth', 'cart_trajectory', '8226', '0.0.0.0'):
                if needle in text:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: {needle}')
            if p.suffix == '.py':
                mods = imported_modules(ast.parse(text), 'backend')
                offenders += [f'{p.name}: imports {m}' for m in mods if m.split('.')[0] in ISAAC_PREFIXES]
        self.assertEqual(offenders, [])

    def test_viewer_has_no_external_resources(self):
        for p in sorted((ROOT / 'frontend').rglob('*')):
            if p.is_file():
                text = p.read_text(encoding='utf-8')
                self.assertNotRegex(text, r'(src|href)=["\']https?://', p.name)
                self.assertNotRegex(text, r'fetch\(["\']https?://', p.name)

    def test_gateway_and_viewer_do_not_compute_fusion_dimensions_or_displacement(self):
        """All fusion quantities (v_est, robust L/W/H, portal bbox, window displacement) come from fusion/."""
        offenders = []
        forbidden_defs = {'cloud_dimensions', 'cart_bbox_portal', '_display_displacement'}
        for p in sorted((ROOT / 'backend').rglob('*.py')):
            if '__pycache__' in p.parts:
                continue
            tree = ast.parse(p.read_text(encoding='utf-8'))
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name in forbidden_defs:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: defines {node.name}')
                if isinstance(node, ast.Attribute) and node.attr == 'percentile':
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: calls .percentile()')
        for p in sorted((ROOT / 'frontend').rglob('*.js')):
            text = p.read_text(encoding='utf-8')
            for needle in ('cloud_dimensions', 'cart_bbox_portal', '_display_displacement', 'percentile'):
                if needle in text:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: {needle}')
        self.assertEqual(offenders, [])


class LayeringBoundaryTests(unittest.TestCase):
    """All colouring math lives in fusion/ (pure helpers in portal_core); gateway relays, viewer renders."""

    FUSION_NAMES = {'project_points', 'project_point', 'project_compact', 'distort_normalized', 'depth_buffer',
                    'dilate_cells_for_depth', 'visible_in_camera', 'select_colours', 'sample_colours',
                    'sample_corners', 'selection_weights', 'voxel_keys', 'VoxelColours', 'VoxelThermal',
                    'VoxelRingStore', 'RgbColouriser'}

    def test_gateway_uses_no_projection_or_colouring_math(self):
        offenders = []
        for path in sorted((ROOT / 'backend').rglob('*.py')):
            tree = ast.parse(path.read_text(encoding='utf-8'))
            names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
            names |= {a.name for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) for a in n.names}
            names |= {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
            mods = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
            bad = sorted(names & self.FUSION_NAMES) + sorted(m for m in mods if m.startswith('fusion.') and m not in
                                                             ('fusion.online', 'fusion.lidar.background'))
            if bad:
                offenders.append(f'{path.name}: {bad}')
        self.assertEqual(offenders, [])

    def test_viewer_samples_no_pixels_and_computes_no_colour(self):
        forbidden = re.compile(r'getImageData|zbuffer|depthBuffer|max_frame_offset|occlusion_tolerance|v_est\s*\*')
        offenders = []
        for path in sorted((ROOT / 'frontend').rglob('*.js')):
            for i, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
                if forbidden.search(line):
                    offenders.append(f'{path.name}:{i}: {line.strip()[:80]}')
        self.assertEqual(offenders, [])
