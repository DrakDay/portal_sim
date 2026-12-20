"""portal_core/diagnostics/kit_log.py: pointing Kit's log at the run, and reading it back.

The fixtures below are real lines from this machine's Kit logs (Isaac Sim 6.2, 2026-12-20), including
the ones that made the first version of the scanner useless: extension-startup lines that merely mention
`isaacsim.replicator...` in their source field, and the healthy "CUDA available (... device memory)"
line. Both were counted as findings until the patterns were narrowed to the message text.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from portal_core.diagnostics.kit_log import (format_kit_log_summary, kit_log_args, scan_kit_log)


HEALTHY = """\
2026-12-19T08:43:17Z [Info] [carb] Logging to file: C:/Users/x/.nvidia-omniverse/logs/Kit/kit.log
2026-12-19T08:43:19Z [1,380ms] [Info] [omni.ext.plugin] About to startup: [ext: omni.kit.pip_archive-0.0.0] (order: -1000) Triggered by: isaacsim.replicator.nurec_utils-0.1.3
2026-12-19T08:43:20Z [2,995ms] [Info] [omni.physx.foundation.plugin] IOptionalCuda: CUDA available (1 device, 16276 MiB device memory).
2026-12-19T08:43:25Z [7,822ms] [Warning] [pxr.Semantics] pxr.Semantics is deprecated - please use Semantics instead
2026-12-19T08:43:56Z [38,517ms] [Info] [rtx.scenedb] Gaussian prim loaded: /World/Environment/room/Splats, count=994957
"""

TROUBLED = """\
2026-12-19T08:33:18Z [568,550ms] [Error] [rtx.hydra] Invalid USD RenderProduct Prim: /Render/OmniverseKit/HydraTextures/x
2026-12-19T09:47:10Z [3,832,891ms] [Error] [omni.usd] '/app/useFabricSceneDelegate' is enabled, but usdrt::population::IUtils could not be created. Is UsdRt enabled?
2026-12-19T08:44:08Z [50,150ms] [Warning] [omni.rtx] DLSS increasing input dimensions: Render resolution of (480, 270) is below minimal input resolution of 300.
2026-12-19T08:50:00Z [60,000ms] [Warning] [rtx.scenedb] Gaussian particle field failed to load; falling back to empty
2026-12-19T08:51:00Z [61,000ms] [Error] [omni.physx] rigidBodyEnabled on a non-root articulation link is not supported
2026-12-19T08:52:00Z [62,000ms] [Warning] [carb.graphics] VRAM allocation failed: out of memory
"""


class LogArguments(unittest.TestCase):
    def test_the_arguments_name_the_requested_file(self):
        target = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'probe' / 'kit.log'
        args = kit_log_args(target)
        self.assertIn(f'--/log/file={target.as_posix()}', args)
        self.assertIn('--/log/enabled=true', args)

    def test_the_directory_is_created(self):
        """Kit keeps its default location when the path cannot be opened, which looks like no log."""
        target = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'a' / 'b' / 'kit.log'
        kit_log_args(target)
        self.assertTrue(target.parent.is_dir())

    def test_the_path_is_posix_even_on_windows(self):
        target = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'kit.log'
        self.assertNotIn('\\', [a for a in kit_log_args(target) if a.startswith('--/log/file=')][0])


class ScanLog(unittest.TestCase):
    def write(self, text: str) -> Path:
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'kit.log'
        path.write_text(text, encoding='utf-8')
        return path

    def test_a_missing_log_is_reported_not_raised(self):
        """A probe that crashed before Kit opened its log must still report what else it found."""
        summary = scan_kit_log(Path('nowhere') / 'kit.log')
        self.assertFalse(summary['available'])
        self.assertEqual(summary['lines'], 0)
        self.assertIn('not written', format_kit_log_summary(summary))

    def test_a_healthy_log_reports_the_splat_load_and_nothing_else(self):
        summary = scan_kit_log(self.write(HEALTHY))
        self.assertTrue(summary['available'])
        self.assertEqual(summary['levels'], {'Info': 4, 'Warning': 1})
        self.assertEqual(summary['splats'], [{'prim': '/World/Environment/room/Splats', 'count': 994957}])
        # The two lines that the first version of this scanner mis-reported.
        self.assertNotIn('gaussian', summary['categories'],
                         'an extension-startup line naming isaacsim.replicator is not a 3DGS problem')
        self.assertNotIn('vram', summary['categories'],
                         '"CUDA available (... device memory)" is good news, not a VRAM finding')
        self.assertIn('nothing in the watched categories', format_kit_log_summary(summary))

    def test_a_troubled_log_finds_each_category(self):
        summary = scan_kit_log(self.write(TROUBLED))
        found = summary['categories']
        self.assertEqual(found['error']['count'], 3)
        self.assertEqual(found['gaussian']['count'], 1)       # the failed particle field, not the healthy load
        self.assertEqual(found['vram']['count'], 1)
        self.assertEqual(found['physx']['count'], 1)
        self.assertGreaterEqual(found['hydra']['count'], 1)
        self.assertGreaterEqual(found['rtx_fallback']['count'], 1)
        self.assertIn('rigidBodyEnabled', str(found['physx']['excerpts']))

    def test_excerpts_are_capped_but_counts_are_not(self):
        """A rise must stay visible even when the text is boilerplate repeated hundreds of times."""
        path = self.write('\n'.join(
            f'2026-12-19T08:00:0{i % 10}Z [{i}ms] [Error] [omni.usd] failure number {i}' for i in range(50)))
        summary = scan_kit_log(path, excerpts=3)
        self.assertEqual(summary['categories']['error']['count'], 50)
        self.assertEqual(len(summary['categories']['error']['excerpts']), 3)

    def test_lines_kit_writes_before_the_elapsed_field_are_parsed(self):
        """The first lines of every real log have no [NNNms] field."""
        summary = scan_kit_log(self.write(
            '2026-12-19T08:43:17Z [Error] [carb] something went wrong before the clock started\n'))
        self.assertEqual(summary['categories']['error']['count'], 1)

    def test_undecodable_bytes_do_not_hide_the_log(self):
        """Kit writes asset paths and driver strings that are not always valid UTF-8."""
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'kit.log'
        path.write_bytes('2026-12-19T08:00:00Z [0ms] [Error] [omni.usd] bad path \udcff\n'
                         .encode('utf-8', 'surrogateescape'))
        summary = scan_kit_log(path)
        self.assertEqual(summary['categories']['error']['count'], 1)

    def test_it_reads_a_real_kit_log_when_one_is_present(self):
        logs = sorted(Path.home().joinpath('.nvidia-omniverse/logs/Kit').rglob('kit_*.log'))
        if not logs:
            self.skipTest('no Kit log on this machine')
        summary = scan_kit_log(logs[-1])
        self.assertTrue(summary['available'])
        self.assertGreater(summary['lines'], 100)
        self.assertIn('Info', summary['levels'])
        # Whatever it contains, the summary must render.
        self.assertIsInstance(format_kit_log_summary(summary), str)


if __name__ == '__main__':
    unittest.main()
