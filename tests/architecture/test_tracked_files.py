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

    def tracked(self):
        import subprocess
        try:
            out = subprocess.run(['git', 'ls-files', 'config', 'assets'], cwd=ROOT, capture_output=True, text=True,
                                 timeout=30, check=True).stdout.split()
        except (OSError, subprocess.SubprocessError):
            out = [str(p.relative_to(ROOT)) for d in ('config', 'assets') for p in (ROOT / d).rglob('*') if p.is_file()]
        return [ROOT / f for f in out if Path(f).suffix.lower() in ('.json', '.yaml', '.yml', '.usda', '.usd', '.txt')]

    def test_no_absolute_or_drive_letter_paths(self):
        files = self.tracked()
        self.assertIn(ROOT / 'assets' / 'portal_scene.usd', files)
        offenders = []
        for path in files:
            data = path.read_bytes()
            for m in self.DRIVE.finditer(data):
                offenders.append(f'{path.relative_to(ROOT).as_posix()}@{m.start()}: {data[max(0, m.start() - 30):m.end() + 30]!r}')
        self.assertEqual(offenders, [])

    def test_scene_sidecar_references_and_roots_are_repository_relative(self):
        info = json.loads((ROOT / 'assets' / 'portal_scene.json').read_text(encoding='utf-8'))
        refs = info['asset_references']
        self.assertTrue(refs)
        self.assertTrue(all(r.startswith('./') for r in refs), refs)
        self.assertIn('./source/projectroom/cameras.usda', refs)
        runtime = info['resolved_config']['runtime']
        for key in ('runs_root', 'output_root', 'lab_assets_root', 'source_scan_root'):
            self.assertFalse(Path(runtime[key]).is_absolute() or Path(runtime[key]).anchor, (key, runtime[key]))
        self.assertEqual(info['resolved_config']['lab_room']['source']['dir'], 'assets/source/projectroom')
        self.assertIn('max_consecutive_bad_frames', info['resolved_config']['capture']['rgb_io'])
