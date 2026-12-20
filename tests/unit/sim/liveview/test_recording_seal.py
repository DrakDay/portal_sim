"""The gantry's recording stops at the seal, and the live LiDAR stream does not.

[USER 2026-12-20] Until this was added, the five gantry cameras and the two gantry LiDAR went on recording
for the whole of a robot dispatch. In pass_20261219_182725 that put tens of seconds of parked-cart stills
on the end of every gantry video and wrote 1274 standing scans a side -- enough that offline fusion replay
concluded no cart had passed at all (v_est_final -0.002 m/s, defects []).

The requirement has two halves, and the second is the one easy to break while fixing the first: the LiDAR
stops WRITING but goes on being processed and published, so the browser's 3-D point cloud still shows the
robot walking through the portal.

sim/liveview/session.py and sim/acquisition/session.py both need Isaac Sim (omni.replicator at import),
so this works two ways. The scan decision is pure dictionary logic, so the real functions are lifted out of
the syntax tree and executed against a stand-in holder -- that tests the behaviour, not a transcription of
it. The wiring that cannot be executed (which call sites seal, which gate the video) is checked as
structure.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT

LIVE = ROOT / 'sim' / 'liveview' / 'session.py'
ACQ = ROOT / 'sim' / 'acquisition' / 'session.py'
RGB = ROOT / 'sim' / 'acquisition' / 'rgb.py'
THERMAL = ROOT / 'sim' / 'acquisition' / 'thermal.py'


def _class(path, name):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(path, cls_name, method):
    cls = _class(path, cls_name)
    return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == method)


def _source(path, cls_name, method):
    return ast.get_source_segment(path.read_text(encoding='utf-8'), _method(path, cls_name, method))


class _Holder:
    """Stands in for _LiveCapture: the two decisions read only these four attributes off self.

    `super().keeps_scan` is the base class's plan-window check, which is what an unsealed, non-mission scan
    falls through to; here it reports the window answer the test set.
    """

    def __init__(self, *, sealed=False, mission_mode=False, in_window=True):
        self.sealed, self.mission_mode, self.in_window = sealed, mission_mode, in_window
        self.base_calls = 0

    def _base_keeps_scan(self, sc):
        self.base_calls += 1
        return self.in_window


def _bind():
    """The real `keeps_scan` and `processes_scan` of _LiveCapture, executable against _Holder.

    Taken from the file so the test cannot drift from the code. `super().keeps_scan(sc)` is the only thing
    a plain object cannot answer, so that one call is rewritten to the holder's stand-in; everything else --
    the order of the checks, the stamping, which branch wins -- runs exactly as written.
    """
    src = []
    for name in ('keeps_scan', 'processes_scan'):
        text = _source(LIVE, '_LiveCapture', name)
        assert text is not None, f'_LiveCapture.{name} not found'
        src.append(text.replace('super().keeps_scan(sc)', 'self._base_keeps_scan(sc)'))
    namespace: dict = {}
    exec('\n'.join(s.replace('\n    ', '\n') for s in src), namespace)   # noqa: S102 - our own source
    keeps, processes = namespace['keeps_scan'], namespace['processes_scan']
    # processes_scan calls self.keeps_scan: give the holder the real one, so the two are composed here
    # exactly as they are on the class.
    _Holder.keeps_scan = keeps
    return keeps, processes


class ScanDecision(unittest.TestCase):
    """What a sealed recording does with a scan: publish it, do not write it."""

    def setUp(self):
        self.keeps, self.processes = _bind()

    def test_an_unsealed_scan_in_the_window_is_kept(self):
        h = _Holder(in_window=True)
        self.assertTrue(self.keeps(h, {}))
        self.assertEqual(h.base_calls, 1, 'the plan window must still decide an ordinary pass scan')

    def test_an_unsealed_scan_outside_the_window_is_not_kept(self):
        self.assertFalse(self.keeps(_Holder(in_window=False), {}))

    def test_a_mission_scan_is_kept_without_asking_the_window(self):
        h = _Holder(mission_mode=True, in_window=False)
        sc = {}
        self.assertTrue(self.keeps(h, sc))
        self.assertTrue(sc['mission'], 'the mission claim is stamped for _write_scans to read later')
        self.assertEqual(h.base_calls, 0)

    def test_a_sealed_scan_is_not_kept(self):
        h = _Holder(sealed=True, in_window=True)
        sc = {}
        self.assertFalse(self.keeps(h, sc), 'a sealed recording writes nothing')
        self.assertTrue(sc['sealed'], 'the seal is stamped, so the end-of-pass write refuses it too')

    def test_the_seal_overrides_mission_mode(self):
        """Sealing happens AT the dispatch, which is also what turns mission_mode on. The seal wins, or
        the dispatch would re-open the recording it was meant to close."""
        h = _Holder(sealed=True, mission_mode=True, in_window=True)
        self.assertFalse(self.keeps(h, {}))

    def test_a_stamped_seal_survives_the_flag_being_cleared(self):
        """_write_scans asks again at the end of the pass, by which time the next pass may have unsealed."""
        self.assertFalse(self.keeps(_Holder(sealed=False, in_window=True), {'sealed': True}))

    def test_a_sealed_scan_is_still_processed(self):
        """The half of the requirement that is easy to lose: returns are still computed, so the scan still
        reaches publish_scan and the browser's point cloud keeps moving."""
        h = _Holder(sealed=True, in_window=True)
        sc = {}
        self.assertFalse(self.keeps(h, sc))
        self.assertTrue(self.processes(h, sc), 'a sealed scan must still be turned into points')

    def test_a_scan_outside_the_window_and_unsealed_is_not_processed(self):
        """Not sealed and not in the window is the ordinary warm-up/boundary case: nothing to publish."""
        self.assertFalse(self.processes(_Holder(sealed=False, in_window=False), {}))


class BaseContract(unittest.TestCase):
    """CaptureSession, which an offline pass uses, must answer processes_scan the same as keeps_scan."""

    def test_the_base_class_defines_processes_scan(self):
        names = {n.name for n in _class(ACQ, 'CaptureSession').body if isinstance(n, ast.FunctionDef)}
        self.assertIn('processes_scan', names,
                      'on_scan calls processes_scan; without a base definition an offline pass raises')

    def test_the_base_processes_scan_defers_to_keeps_scan(self):
        src = _source(ACQ, 'CaptureSession', 'processes_scan')
        self.assertIn('self.keeps_scan(sc)', src,
                      'an offline pass has no viewer to feed: processing a scan it will not write is waste')

    def test_on_scan_computes_returns_for_a_processed_scan_not_only_a_kept_one(self):
        """The one-line regression that would silently empty the live view: `if in_window:` guarding the
        returns means a sealed scan never gets a `final`, and publish_scan is skipped for want of one."""
        src = _source(ACQ, 'CaptureSession', 'on_scan')
        self.assertIn('process = in_window or self.processes_scan(sc)', src)
        self.assertIn('if process:', src)
        self.assertNotIn('if in_window:', src, 'the returns must be gated on `process`, not on `in_window`')

    def test_the_disk_write_is_still_gated_on_the_window(self):
        """_stream_scan takes in_window, not process: that is what stops the sealed scan reaching disk."""
        self.assertIn('self._stream_scan(side, sc, in_window)', _source(ACQ, 'CaptureSession', 'on_scan'))


class VideoSeal(unittest.TestCase):
    """The five gantry cameras stop writing video at the seal."""

    def test_rgb_declares_the_flag(self):
        self.assertIn('sealed', {t.id for n in _class(RGB, 'RgbCapture').body if isinstance(n, ast.Assign)
                                 for t in n.targets if isinstance(t, ast.Name)})

    def test_thermal_declares_the_flag(self):
        self.assertIn('sealed', {t.id for n in _class(THERMAL, 'ThermalCapture').body if isinstance(n, ast.Assign)
                                 for t in n.targets if isinstance(t, ast.Name)})

    def test_rgb_skips_the_video_when_sealed(self):
        self.assertIn("channel.get('video') if not self.sealed else None", _source(RGB, 'RgbCapture', '_accept'))

    def test_rgb_still_gates_its_lossless_frames_on_the_window(self):
        """The two-stream rule stands (PROJECT_SPEC): the seal shortens the video, it does not un-gate the PNGs."""
        self.assertIn('if kept is None:', _source(RGB, 'RgbCapture', '_accept'))

    def test_thermal_skips_the_video_when_sealed(self):
        self.assertIn('self.sealed', _source(THERMAL, 'ThermalCapture', '_submit_video'))

    def test_thermal_skips_the_synthesis_when_sealed(self):
        """Outside the window a thermal frame is synthesised only to feed the video. Sealed, that whole
        cost is pointless, so it is skipped before the synthesis rather than discarded after it."""
        self.assertIn('not self.sealed', _source(THERMAL, 'ThermalCapture', 'on_frame'))


class SealWiring(unittest.TestCase):
    """When the seal is applied, and that it is lifted again for the next recording."""

    def setUp(self):
        self.text = LIVE.read_text(encoding='utf-8')
        self.cls = _class(LIVE, 'LiveSession')

    def _calls(self, name):
        return [n.lineno for n in ast.walk(self.cls)
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == name]

    def test_the_session_defines_both(self):
        names = {n.name for n in self.cls.body if isinstance(n, ast.FunctionDef)}
        self.assertLessEqual({'_seal_recording', '_unseal_recording'}, names)

    def test_dispatching_seals_even_mid_window(self):
        src = _source(LIVE, 'LiveSession', '_start_mission_capture')
        self.assertIn("_seal_recording('the robot was dispatched')", src)

    def test_the_cart_leaving_its_window_seals_on_both_step_paths(self):
        """A pass runs through _step_body, a pass carrying a mission through the MISSION branch. The cart
        finishes its window on whichever is current, so both have to seal or the seal depends on timing."""
        for method in ('_step_body', '_step_mission'):
            with self.subTest(method=method):
                src = _source(LIVE, 'LiveSession', method)
                self.assertIn("_seal_recording('the cart finished its window')", src)

    def test_both_recording_starts_unseal(self):
        """A pass start and a post-pass mission each open a recording that has written nothing yet; a seal
        left over from the previous one would silence it completely."""
        self.assertGreaterEqual(len(self._calls('_unseal_recording')), 2)

    def test_sealing_is_idempotent(self):
        src = _source(LIVE, 'LiveSession', '_seal_recording')
        self.assertIn('if cap.sealed:', src)
        self.assertIn('return', src)

    def test_the_seal_reaches_both_captures(self):
        for src in (_source(LIVE, 'LiveSession', '_seal_recording'),
                    _source(LIVE, 'LiveSession', '_unseal_recording')):
            self.assertIn('cap.rgb_capture, cap.thermal_capture', src)

    def test_the_manifest_reports_what_the_seal_withheld(self):
        """A reader of the manifest must be able to tell a sealed recording from a broken one."""
        self.assertIn('gantry_sealed', self.text)
        self.assertIn('gantry_sealed_scans_published_not_written', self.text)


if __name__ == '__main__':
    unittest.main()
