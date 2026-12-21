"""The gantry's recording stops at the seal, and the live LiDAR stream does not.

[USER 2026-12-20] Until this was added, the five gantry cameras and the two gantry LiDAR went on recording
for the whole of a robot dispatch. In pass_20261219_182725 that put tens of seconds of parked-cart stills
on the end of every gantry video and wrote 1274 standing scans a side -- enough that offline fusion replay
concluded no cart had passed at all (v_est_final -0.002 m/s, defects []).

The requirement has two halves, and the second is the one easy to break while fixing the first: the LiDAR
stops WRITING but goes on being processed and published, so the browser's 3-D point cloud still shows the
robot walking through the portal.

sim/liveview/session.py and sim/acquisition/session.py both need Isaac Sim (omni.replicator at import),
so this works three ways. The seal RULES are `sim/liveview/recording.py`, which needs nothing, so
SealControllerTests drives the real controller. The scan decision is pure dictionary logic, so those two
functions are lifted out of the syntax tree and executed against a stand-in holder -- that tests the
behaviour, not a transcription of it. Only the wiring that cannot be executed (which call sites seal,
which gate the video) is checked as structure.
"""
from __future__ import annotations

import ast
import unittest

from sim.liveview.recording import LiveRecordingController
from tests.fixtures.repository import ROOT

LIVE = ROOT / 'sim' / 'liveview' / 'session.py'
COORD = ROOT / 'sim' / 'liveview' / 'mission_coordinator.py'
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


def _function_source(path, name):
    """A module-level function's source, for guards on code that is not in a class."""
    text = path.read_text(encoding='utf-8')
    node = next(n for n in ast.parse(text).body if isinstance(n, ast.FunctionDef) and n.name == name)
    return ast.get_source_segment(text, node)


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

    def test_thermal_skips_the_video_encode_when_sealed(self):
        """A sealed thermal frame is still synthesised -- the viewer is shown it (LivePreviewSurvivesSeal
        below) -- but nothing of it reaches the video."""
        self.assertIn('not self.sealed', _source(THERMAL, 'ThermalCapture', 'on_frame'))


class LivePreviewSurvivesSeal(unittest.TestCase):
    """[USER 2026-12-20] The five gantry cameras keep streaming to the browser after the seal.

    The recording stops; the PICTURES do not. An operator watching a dispatch needs to see the portal,
    and until this was added the live JPEG sat after `if kept is None: return` in both captures -- so
    the moment the cart left its window (which is also when the recording seals) all five panels went
    dark in the viewer for the whole mission.
    """

    def test_rgb_publishes_a_preview_for_an_ungated_frame(self):
        """The preview call must sit on the `kept is None` branch -- the path that records nothing --
        and before its `return`, or the viewer never sees it. Checked on the syntax tree rather than on
        the text, because the branch carries a comment that mentions returning."""
        fn = _method(RGB, 'RgbCapture', '_accept')
        branch = next(n for n in ast.walk(fn)
                      if isinstance(n, ast.If) and ast.unparse(n.test) == 'kept is None')
        calls = [ast.unparse(s.value.func) for s in branch.body
                 if isinstance(s, ast.Expr) and isinstance(s.value, ast.Call)]
        self.assertIn('self._publish_live', calls)
        self.assertTrue(any(isinstance(s, ast.Return) for s in branch.body),
                        'the branch must still stop before the recording path')

    def test_the_rgb_preview_is_marked_as_not_recorded(self):
        """Nothing downstream may mistake a preview for a sample: no sequence number, recorded False."""
        src = _source(RGB, 'RgbCapture', '_publish_live')
        self.assertIn('recorded=False', src)
        self.assertIn('seq=seq', src)

    def test_thermal_synthesises_an_ungated_frame_for_the_viewer(self):
        src = _source(THERMAL, 'ThermalCapture', 'on_frame')
        self.assertIn('self.publisher is not None', src,
                      'an ungated frame is synthesised when there is a viewer, not only a video')
        self.assertIn('_ungated_frame', src)

    def test_the_thermal_preview_carries_no_radiometric_grid(self):
        """fusion/thermal/frames.py reads entry['radiometric'] as a temperature source. An ungated frame
        is not a recorded sample -- no manifest accounts for it -- so the grid is removed rather than
        left for every consumer to remember to check."""
        src = _source(THERMAL, 'ThermalCapture', '_publish_live')
        self.assertIn("live_entry.pop('radiometric', None)", src)

    def test_the_thermal_preview_is_marked_as_not_recorded(self):
        self.assertIn('recorded=False', _source(THERMAL, 'ThermalCapture', '_ungated_frame'))


class PreviewFrameFiltering(unittest.TestCase):
    """What the window-outside preview path refuses to do.

    A preview is produced from a delivery NOTHING has vetted -- the gate rejected it. Three things have
    to hold: a frame with no picture in it is dropped rather than encoded and logged, the thermal
    synthesis (the most expensive step in that class) honours the browser's preview rate when there is
    no video to record, and every worker task the path submits is drained by `stop()`.
    """

    def test_both_captures_filter_the_frame_before_previewing_it(self):
        """`DeliveryGate.unusable` is the gate's OWN rule set: one definition of a broken buffer, so the
        preview cannot disagree with the recording about which frames were faulty."""
        for src, where in ((_source(RGB, 'RgbCapture', '_accept'), 'rgb'),
                           (_source(THERMAL, 'ThermalCapture', '_ungated_frame'), 'thermal')):
            with self.subTest(where):
                self.assertIn('unusable(', src)

    def test_the_rgb_filter_runs_before_the_publish(self):
        """On the syntax tree: an unusable frame must return, not fall through to _publish_live."""
        fn = _method(RGB, 'RgbCapture', '_accept')
        branch = next(n for n in ast.walk(fn)
                      if isinstance(n, ast.If) and ast.unparse(n.test) == 'kept is None')
        checked = [i for i, n in enumerate(branch.body)
                   if isinstance(n, ast.Assign) and 'unusable' in ast.unparse(n.value)]
        published = [i for i, n in enumerate(branch.body)
                     if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)
                     and ast.unparse(n.value.func) == 'self._publish_live']
        self.assertTrue(checked, 'the branch must ask the gate whether the frame can be shown')
        self.assertTrue(published, 'the branch must still publish a usable frame')
        self.assertLess(checked[0], published[0], 'the frame must be checked before it is published')

    def test_the_thermal_preview_honours_the_browser_rate_only_without_a_video(self):
        """`preview_every` limits what a BROWSER receives. With a video open the recording's cadence is
        the camera's, so every ungated frame is still synthesised for it."""
        src = _source(THERMAL, 'ThermalCapture', '_ungated_frame')
        self.assertIn("preview_every", src)
        self.assertIn('if video is None:', src,
                      'the rate limit applies to the preview-only case, never when a video is recording')

    def test_the_thermal_preview_future_is_tracked_and_back_pressured(self):
        """An untracked future raced `stop()`: the pool shut down and the video closed under a frame
        still being synthesised, and its failures were never reported because nothing called result()."""
        src = _source(THERMAL, 'ThermalCapture', '_ungated_frame')
        self.assertIn("ch['futures'].append(future)", src, 'stop() drains futures; an untracked task races it')
        self.assertIn("ch['slots'].acquire()", src, 'the same bounded back-pressure as a gated frame')
        self.assertIn("ch['slots'].release()", src, 'a submit that raises must give its slot back')

    def test_stop_drains_every_future_before_closing_the_pool_and_video(self):
        src = _source(THERMAL, 'ThermalCapture', 'stop')
        body = src.index("for f in ch['futures']")
        self.assertLess(body, src.index("ch['pool'].shutdown"), 'futures are drained before the pool closes')
        self.assertLess(src.index("ch['pool'].shutdown"), src.index("['video'].close()"),
                        'the video closes after the pool, so every synthesised frame has reached it')

    def test_the_preview_rate_arithmetic_keeps_the_first_frame_and_every_kth(self):
        """The counter the path uses: frame 1 is shown, then every `preview_every`-th.

        Pure arithmetic, extracted from the branch so the cadence is pinned without Isaac. At 30 fps
        with a 15 Hz preview (`preview_every` 2) the browser gets half the ungated frames.
        """
        for every, expect in ((1, list(range(1, 7))), (2, [1, 3, 5]), (3, [1, 4])):
            with self.subTest(preview_every=every):
                seen, shown = 0, []
                for frame in range(1, 7):
                    seen += 1
                    if (seen - 1) % every:
                        continue
                    shown.append(frame)
                self.assertEqual(shown, expect)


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

    def test_a_dispatch_no_longer_seals_at_the_alert(self):
        """[USER 2026-12-20, plan A] REPLACES test_dispatching_seals_even_mid_window.

        Sealing at the dispatch was the earlier decision (2026-12-20): the alert had been raised, so what
        the gantry saw next was a cart rolling to a stop. Measuring the run it produced changed it.
        pass_20261220_132624 alerted at t=2.17 s of a 1.0->7.4 s window and lost 88 of 134 RGB frames --
        not to the seal but to the PhysicsScene the dispatch built mid-pass. A mid-window dispatch is now
        queued instead, so the only thing that ends the cart's recording is the cart finishing its window.
        """
        src = _source(COORD, 'MissionCoordinator', 'start_capture')
        self.assertNotIn("'the robot was dispatched'", src,
                         'a dispatch must no longer be a reason to seal: the window close is')
        self.assertIn('_close_window()', src)

    def test_closing_the_window_is_what_seals(self):
        """Every window close goes through _close_window, which records the moment for the orchestrator
        (status `lifecycle.window_closed_t`, 2026-12-21) and seals with the one reason."""
        src = _source(LIVE, 'LiveSession', '_close_window')
        self.assertIn("_seal_recording('the cart finished its window')", src)
        self.assertIn("lc['window_closed_t'] = self._sim_t()", src)

    def test_a_mid_window_dispatch_is_queued_rather_than_started(self):
        """The queue is what keeps the physics out of the cart's window; see sim/liveview/commands.py."""
        src = _function_source(ROOT / 'sim' / 'liveview' / 'commands.py', '_mission')
        self.assertIn('cart_window_open()', src)
        self.assertIn('queue_mission', src)

    def test_the_queued_dispatch_seals_before_it_starts_the_robot(self):
        """Order matters: the gantry must be sealed whether or not the dispatch then succeeds."""
        src = _source(LIVE, 'LiveSession', '_dispatch_pending_mission')
        seal = src.index('_close_window()')
        start = src.index('_start_mission')
        self.assertLess(seal, start, 'seal first, then dispatch')

    def test_the_cart_leaving_its_window_seals_on_both_step_paths(self):
        """A pass runs through _step_body, a pass carrying a mission through the coordinator's step. The
        cart finishes its window on whichever is current, so both have to seal or the seal depends on
        timing."""
        for path, cls, method in ((LIVE, 'LiveSession', '_step_body'),
                                  (COORD, 'MissionCoordinator', 'step')):
            with self.subTest(method=f'{cls}.{method}'):
                src = _source(path, cls, method)
                self.assertIn('_close_window()', src)

    def test_both_recording_starts_unseal(self):
        """A pass start and a post-pass mission each open a recording that has written nothing yet; a seal
        left over from the previous one would silence it completely."""
        calls = self._calls('_unseal_recording') + [
            n.lineno for n in ast.walk(_class(COORD, 'MissionCoordinator'))
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
            and n.func.attr == '_unseal_recording']
        self.assertGreaterEqual(len(calls), 2)

    def test_the_session_delegates_to_the_controller(self):
        """The seal rules live in sim/liveview/recording.py, which is executable without Isaac;
        SealControllerTests below drives them for real rather than reading them."""
        for method in ('_seal_recording', '_unseal_recording'):
            with self.subTest(method=method):
                self.assertIn('self.recording.', _source(LIVE, 'LiveSession', method))

    def test_the_manifest_reports_what_the_seal_withheld(self):
        """A reader of the manifest must be able to tell a sealed recording from a broken one.

        Built in sim/liveview/manifest.py since the 2.3b extraction, which is pure Python -- so this
        drives the real function instead of reading it.
        """
        from sim.liveview import manifest as live_manifest

        d = live_manifest.live_diagnostics(
            end_reason='completed', epoch=3, generation='abc', live_dropped=dict(scan=0),
            presentation_frames=10, presentation_dropped=0, sealed=True, sealed_scans=580,
            seal_status=dict(sealed=True, seal_configured=True, pause_configured=False))
        self.assertTrue(d['gantry_sealed'])
        self.assertEqual(d['gantry_sealed_scans_published_not_written'], 580)
        self.assertIn('processed and published', d['gantry_sealed_note'])
        self.assertEqual(d['gantry_seal']['seal_configured'], True)

    def test_an_unsealed_pass_says_so_rather_than_omitting_it(self):
        """Absent keys and false keys read the same to a human and differently to a script."""
        from sim.liveview import manifest as live_manifest

        d = live_manifest.live_diagnostics(
            end_reason='reset', epoch=1, generation='abc', live_dropped=dict(scan=2),
            presentation_frames=0, presentation_dropped=0, sealed=False, sealed_scans=0,
            seal_status=dict(sealed=False, seal_configured=True, pause_configured=False))
        self.assertEqual((d['gantry_sealed'], d['gantry_sealed_scans_published_not_written']), (False, 0))
        self.assertFalse(d['completed'], 'only end_reason "completed" completes a pass')

    def test_the_session_feeds_the_live_seal_status_into_the_manifest(self):
        """The builder above is only as good as what the session hands it."""
        self.assertIn('seal_status=self.recording.status()', self.text)


class _Capture:
    """Stands in for RgbCapture / ThermalCapture: the two attributes the controller touches."""

    def __init__(self, streams=(), *, fails=False):
        self.sealed = False
        self.streams = list(streams)
        self.fails = fails
        self.rendering = []

    def set_rendering(self, enabled):
        self.rendering.append(bool(enabled))
        if self.fails:
            raise RuntimeError('Kit said no')
        return {s: bool(enabled) for s in self.streams}


class _Cap:
    """Stands in for _LiveCapture: the seal state and the two camera captures."""

    def __init__(self, rgb=None, thermal=None):
        self.sealed = False
        self.sealed_scans = 0
        self.rgb_capture = rgb
        self.thermal_capture = thermal


class SealControllerTests(unittest.TestCase):
    """sim/liveview/recording.py, driven for real: no Isaac is needed to decide what a seal stops."""

    def _controller(self, *, enabled=True, pause=True, fails=False):
        rgb = _Capture(['rgb_top', 'rgb_left', 'rgb_right'], fails=fails)
        thermal = _Capture(['thermal_left', 'thermal_right'], fails=fails)
        cap = _Cap(rgb, thermal)
        ctrl = LiveRecordingController(cap, enabled=enabled, pause_camera_rendering=pause)
        return ctrl, cap, rgb, thermal

    def test_the_configured_defaults_are_the_users(self):
        """[USER 2026-12-20] seal on, camera pause off: every instrument keeps running and streaming
        through a dispatch unless a performance A/B asks otherwise."""
        ctrl = LiveRecordingController(_Cap())
        self.assertTrue(ctrl.enabled)
        self.assertFalse(ctrl.pause_camera_rendering)

    def test_sealing_can_be_switched_off_entirely(self):
        """capture.seal.enabled false: all seven gantry streams go on recording through a dispatch."""
        ctrl, cap, rgb, thermal = self._controller(enabled=False)
        self.assertFalse(ctrl.seal('the robot was dispatched'))
        self.assertFalse(cap.sealed)
        self.assertFalse(rgb.sealed)
        self.assertFalse(thermal.sealed)
        self.assertEqual(rgb.rendering, [], 'nothing is paused when there is no seal to hang it on')
        self.assertEqual(ctrl.seals, 0)

    def test_the_camera_pause_needs_a_seal_to_hang_on(self):
        ctrl, _, rgb, _ = self._controller(enabled=False, pause=True)
        ctrl.seal('dispatched')
        self.assertEqual(rgb.rendering, [])
        self.assertIsNone(ctrl.paused_cameras)

    def test_sealing_marks_the_capture_and_both_cameras(self):
        ctrl, cap, rgb, thermal = self._controller()
        self.assertTrue(ctrl.seal('the cart finished its window'))
        self.assertTrue(cap.sealed)
        self.assertTrue(rgb.sealed)
        self.assertTrue(thermal.sealed)

    def test_sealing_is_idempotent(self):
        """The two triggers overlap: the cart leaves its window and the robot is dispatched."""
        ctrl, _, rgb, _ = self._controller()
        self.assertTrue(ctrl.seal('first'))
        self.assertFalse(ctrl.seal('second'))
        self.assertEqual(ctrl.seals, 1)
        self.assertEqual(rgb.rendering, [False], 'the cameras must not be paused twice')
        self.assertEqual(ctrl.why, 'first')

    def test_sealing_pauses_all_five_gantry_cameras(self):
        ctrl, _, rgb, thermal = self._controller()
        ctrl.seal('dispatched')
        self.assertEqual(rgb.rendering, [False])
        self.assertEqual(thermal.rendering, [False])
        self.assertEqual(sorted(ctrl.paused_cameras),
                         ['rgb_left', 'rgb_right', 'rgb_top', 'thermal_left', 'thermal_right'])

    def test_the_lidar_is_never_touched(self):
        """The contract: a sealed recording goes on publishing point clouds to the viewer. The controller
        knows only about the two CAMERA captures, so there is nothing it could switch off on the LiDAR."""
        ctrl, cap, _, _ = self._controller()
        ctrl.seal('dispatched')
        self.assertEqual([type(c).__name__ for c in ctrl._captures()], ['_Capture', '_Capture'])
        self.assertFalse(hasattr(cap, 'lidar_rendering_paused'))

    def test_the_pause_can_be_switched_off_for_an_ab_comparison(self):
        ctrl, _, rgb, thermal = self._controller(pause=False)
        ctrl.seal('dispatched')
        self.assertTrue(ctrl.sealed, 'the recording still seals; only the rendering pause is skipped')
        self.assertEqual(rgb.rendering, [])
        self.assertEqual(thermal.rendering, [])
        self.assertIsNone(ctrl.paused_cameras)

    def test_unsealing_clears_the_seal_and_resumes_rendering(self):
        ctrl, cap, rgb, thermal = self._controller()
        ctrl.seal('dispatched')
        cap.sealed_scans = 1274
        ctrl.unseal()
        self.assertFalse(cap.sealed)
        self.assertEqual(cap.sealed_scans, 0)
        self.assertFalse(rgb.sealed)
        self.assertFalse(thermal.sealed)
        self.assertEqual(rgb.rendering, [False, True])
        self.assertIsNone(ctrl.paused_cameras)

    def test_unsealing_resumes_rendering_even_when_the_pause_is_switched_off(self):
        """A session sealed with the switch on, then reconfigured off, must not be left with five
        cameras that never render again."""
        ctrl, _, rgb, _ = self._controller()
        ctrl.seal('dispatched')
        ctrl.pause_camera_rendering = False
        ctrl.unseal()
        self.assertEqual(rgb.rendering, [False, True])

    def test_a_pause_that_fails_does_not_end_the_session(self):
        """It costs performance, not the run; the live loop and the control channel must survive."""
        ctrl, cap, _, _ = self._controller(fails=True)
        with self.assertLogs('sim.liveview.recording', level='ERROR'):
            self.assertTrue(ctrl.seal('dispatched'))
        self.assertTrue(cap.sealed, 'the recording is sealed whether or not rendering could be paused')
        self.assertIsNone(ctrl.paused_cameras)
        self.assertFalse(ctrl.status()['camera_rendering_paused'])

    def test_a_capture_that_does_not_exist_yet_is_skipped(self):
        """A pass builds its captures; _unseal_recording runs before they exist."""
        ctrl = LiveRecordingController(_Cap())
        ctrl.seal('early')
        ctrl.unseal()
        self.assertEqual(ctrl.paused_cameras, None)

    def test_status_reports_the_pause_for_the_manifest(self):
        ctrl, cap, _, _ = self._controller()
        ctrl.seal('the robot was dispatched')
        cap.sealed_scans = 7
        status = ctrl.status()
        self.assertEqual(status['why'], 'the robot was dispatched')
        self.assertEqual(status['scans_not_written'], 7)
        self.assertTrue(status['camera_rendering_paused'])
        self.assertTrue(status['pause_configured'])
        self.assertTrue(status['seal_configured'])
        self.assertEqual(len(status['paused_cameras']), 5)

    def test_status_of_an_unsealed_recording(self):
        ctrl, _, _, _ = self._controller()
        self.assertEqual(ctrl.status()['sealed'], False)
        self.assertEqual(ctrl.status()['paused_cameras'], [])


if __name__ == '__main__':
    unittest.main()
