"""Tracked assets and configuration carry no machine-specific paths."""
from __future__ import annotations

import json
import unittest
from pathlib import Path

from tests.fixtures.repository import ROOT


class PortableTrackedAssets(unittest.TestCase):
    """Tracked assets and config carry no machine-specific absolute paths."""

    # Drive letter (C:/, C:\\), UNC share at a string start (raw or JSON-escaped), common POSIX home/temp roots.
    DRIVE = __import__('re').compile(rb'(?<![A-Za-z0-9])[A-Za-z]:[\\/]|(?:^|(?<=["\'\s=]))(?:\\\\){1,2}[A-Za-z0-9]'
                                     rb'|(?<![\w.])/(?:home|Users|mnt|tmp|var)/')

    # Third-party assets taken as published: their own records are not ours to rewrite. The vendored Spot
    # policies carry Isaac Lab *training* settings (terrain cache_dir, dataset_export_dir_path under /tmp), which
    # play no part in loading the ONNX policy at inference. The rule is about paths this project writes.
    # The scan manifest is the capture tool's own record and names the machine it was exported from
    # (/home/miki/...); it was hidden while assets/source/ was ignored and surfaced when the scan was
    # tracked in LFS (2026-12-18). Nothing reads it at build time -- it is provenance, like the Spot
    # training settings below.
    VENDORED = ('assets/platforms/spot/policies/', 'assets/environments/projectroom/scan/manifest.json')

    def tracked(self, *, include_vendored: bool = False):
        import subprocess
        try:
            out = subprocess.run(['git', 'ls-files', 'config', 'assets'], cwd=ROOT, capture_output=True, text=True,
                                 timeout=30, check=True).stdout.split()
        except (OSError, subprocess.SubprocessError):
            out = [str(p.relative_to(ROOT)) for d in ('config', 'assets') for p in (ROOT / d).rglob('*') if p.is_file()]
        files = [f for f in out if Path(f).suffix.lower() in ('.json', '.yaml', '.yml', '.usda', '.usd', '.txt')]
        if not include_vendored:
            files = [f for f in files if not any(Path(f).as_posix().startswith(v) for v in self.VENDORED)]
        return [ROOT / f for f in files]

    # Binary USD (crate) holds packed floats, so a byte-level path regex matches noise: 38 such matches in the
    # tracked Spot asset, every one surrounded by unprintable bytes (2026-12-17). A match only means something
    # when it sits in text, so in a crate file the asset paths are read through USD instead.
    CRATE_MAGIC = b'PXR-USDC'

    def test_no_absolute_or_drive_letter_paths(self):
        files = self.tracked()
        self.assertIn(ROOT / 'assets' / 'portal_scene.usd', files)
        offenders = []
        for path in files:
            data = path.read_bytes()
            if data.startswith(self.CRATE_MAGIC):
                continue                                    # checked by test_binary_usd_asset_paths_are_relative
            for m in self.DRIVE.finditer(data):
                offenders.append(f'{path.relative_to(ROOT).as_posix()}@{m.start()}: {data[max(0, m.start() - 30):m.end() + 30]!r}')
        self.assertEqual(offenders, [])

    def test_vendored_exclusion_stays_narrow(self):
        """The vendored exclusion must cover only third-party training metadata, and nothing this project writes.

        Pinned so the exclusion cannot quietly grow: these are the only absolute paths it is allowed to hide, and
        they are training-time scratch directories, never read when the ONNX policy is loaded for inference.
        """
        excluded = sorted(set(self.tracked(include_vendored=True)) - set(self.tracked()))
        self.assertEqual([p.relative_to(ROOT).as_posix() for p in excluded],
                         ['assets/environments/projectroom/scan/manifest.json',
                          'assets/platforms/spot/policies/agent.yaml',
                          'assets/platforms/spot/policies/physx_env.yaml',
                          'assets/platforms/spot/policies/spot_env.yaml',
                          'assets/platforms/spot/policies/spot_physx_IO_descriptors.yaml'])
        # Isaac Lab training scratch directories, and the capture machine the scan was exported from.
        allowed = {b'/tmp/isaaclab/terrains', b'/tmp/isaaclab/logs', b'/home/'}
        for path in excluded:
            for m in self.DRIVE.finditer(path.read_bytes()):
                line = path.read_bytes()[m.start():].split(b'\n', 1)[0].strip()
                self.assertTrue(any(line.startswith(a) for a in allowed),
                                f'{path.relative_to(ROOT).as_posix()}: unexpected absolute path {line!r}; the '
                                'vendored exclusion covers Isaac Lab training scratch directories only')

    def test_binary_usd_asset_paths_are_relative(self):
        """Crate-encoded assets: every asset path they declare must resolve inside the repository."""
        from tests.fixtures.usd import load_pxr
        if load_pxr() is None:
            self.skipTest('pxr unavailable')
        from pxr import Sdf
        # Vendored assets included: spot.usd is the crate file this check exists for.
        crates = [p for p in self.tracked(include_vendored=True) if p.read_bytes().startswith(self.CRATE_MAGIC)]
        self.assertTrue(crates, 'no crate-encoded tracked asset found')
        offenders = []
        for path in crates:
            layer = Sdf.Layer.FindOrOpen(str(path))
            self.assertIsNotNone(layer, path)
            for asset in layer.GetCompositionAssetDependencies():
                resolved = (path.parent / asset).resolve() if not Path(asset).is_absolute() else Path(asset)
                if Path(asset).is_absolute() or not resolved.is_relative_to(ROOT):
                    offenders.append(f'{path.relative_to(ROOT).as_posix()} -> {asset}')
        self.assertEqual(offenders, [])

    def test_scene_sidecar_references_and_roots_are_repository_relative(self):
        info = json.loads((ROOT / 'assets' / 'portal_scene.json').read_text(encoding='utf-8'))
        refs = info['asset_references']
        self.assertTrue(refs)
        self.assertTrue(all(r.startswith('./') for r in refs), refs)
        # One reference per asset kind, so a restructure that loses a whole class of asset is caught
        # rather than only a renamed file (the 2026-12-18 move of assets/ into environments / subjects /
        # platforms changed every one of these).
        for expected in ('./environments/projectroom/scan/cameras.usda',
                         './environments/projectroom/room_unified.usdc',
                         './subjects/rail_cart/rail_cart.usd',
                         './platforms/spot/spot.usd'):
            self.assertIn(expected, refs)
        runtime = info['resolved_config']['runtime']
        for key in ('runs_root', 'output_root', 'lab_assets_root', 'source_scan_root'):
            self.assertFalse(Path(runtime[key]).is_absolute() or Path(runtime[key]).anchor, (key, runtime[key]))
        self.assertEqual(info['resolved_config']['lab_room']['source']['dir'], 'assets/environments/projectroom/scan')
        self.assertIn('max_consecutive_bad_frames', info['resolved_config']['capture']['rgb_io'])
