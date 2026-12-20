"""The manifest of a live pass: what `CaptureSession` records, plus what only a live session knows.

`CaptureSession._manifest` builds the part every pass has -- streams, devices, calibration, capture
diagnostics, the cart trajectory. This module adds the live session's own account: the epoch and
generation it ran under, the presentation frames (live only, never recorded), what the live publisher
dropped, whether the gantry's recording was sealed and what that withheld, and the robot dispatch the
pass carried, if any.

**Reporting may never cost a pass its manifest.** The manifest is written without a fallback JSON
encoder, so one unserialisable value in a reporting field would raise inside `writer.finish` and lose
everything the pass recorded. `robot_block` therefore proves its own serialisability first and reduces
itself to a certainly-serialisable form rather than taking the pass down with it.

Pure Python: it reads dictionaries and returns dictionaries, so it needs no Isaac and is tested without
one. The session does the writing.
"""
from __future__ import annotations

import json
import logging

from portal_core.robot.trigger import MISSION_DIR, MISSION_FILE

logger = logging.getLogger(__name__)

SEAL_NOTE = ('[USER 2026-12-20] the gantry stops writing video and scans once the cart leaves its '
             'window or the robot is dispatched; the scans counted here were still processed and '
             'published to the live viewer, only not written')
PRESENTATION_NOTE = ('live only, not recorded (V1); rendered frames include still frames while paused')
WALL_NOTE = 'wall time of timeline updates while running (pauses and still renders excluded)'
STEP_WALL_NOTE = ('wall time of whole loop steps (pose, update, RGB check, presentation grab); excludes '
                  'pacing, control and status between steps')


def live_diagnostics(*, end_reason: str, epoch: int, generation: str, live_dropped: dict,
                     presentation_frames: int, presentation_dropped: int, sealed: bool,
                     sealed_scans: int, seal_status: dict) -> dict:
    """What a live pass adds to `capture_diagnostics`, beyond what any pass records."""
    return dict(
        live_published=True, end_reason=end_reason, completed=end_reason == 'completed',
        epoch=epoch, generation=generation,
        wall_time_s_note=WALL_NOTE,
        live_dropped_by_kind=live_dropped,
        presentation_frames_rendered=presentation_frames,
        presentation_frames_dropped_encode=presentation_dropped,
        presentation_note=PRESENTATION_NOTE,
        gantry_sealed=bool(sealed),
        gantry_sealed_scans_published_not_written=int(sealed_scans),
        gantry_sealed_note=SEAL_NOTE,
        # Recorded so an A/B of capture.seal.pause_camera_rendering can be read off two manifests
        # rather than inferred from a log.
        gantry_seal=seal_status)


def unmeasured_split(wall_s: float, measured_s: float, updates: int) -> tuple[float | None, str | None]:
    """`other` for loop_timing: the loop's wall time minus what was measured inside it, per update.

    Meaningful only when the two cover the same steps. They do not when the caller times a subset of the
    updates the capture session accumulated -- a robot mission stepping outside the pass loop, say -- and
    the subtraction then states an impossible split: pass_20261220_132624 reported -742.37 ms per update,
    its 1348 updates having measured 1018 s inside a 17.54 s window [USER 2026-12-20]. Returns (None,
    why) in that case, so the manifest says the wall clock does not account for these updates instead of
    publishing a negative duration.
    """
    n = max(updates, 1)
    if wall_s + 1e-9 < measured_s:
        return None, (f'not computed: the loop wall ({wall_s:.2f} s) is shorter than the time measured '
                      f'inside it ({measured_s:.2f} s), so it does not cover all {updates} updates')
    return round((wall_s - measured_s) * 1e3 / n, 3), None


def step_timing(*, loop_timing: dict, step_wall_s: float, sim_s: float) -> dict:
    """The loop's own timing for the manifest: how much wall time whole steps took, and the RTF from it."""
    step_wall = max(step_wall_s, 1e-9)
    return dict(loop_timing=loop_timing, step_wall_time_s=round(step_wall, 2),
                realtime_factor_step_wall=round(sim_s / step_wall, 3),
                step_wall_note=STEP_WALL_NOTE)


def robot_block(summary: dict, *, record_exists: bool) -> dict:
    """The manifest's `robot` key for a pass that carried a dispatch.

    [USER 2026-12-20] The pass that carried a dispatch now says so. The full account is
    robot/mission.json (written by MissionPhase.close); this is the pointer and the summary, so a reader
    of the manifest alone knows the robot went out and where to look.
    """
    robot = dict(summary, record=f'{MISSION_DIR}/{MISSION_FILE}' if record_exists else None)
    try:
        json.dumps(robot)           # the manifest is written without a fallback encoder
    except TypeError:
        # A reporting field must never cost the pass its manifest. Reduced to what is certainly
        # serialisable rather than dropped, so the dispatch is still recorded.
        logger.exception('[live] the mission summary is not JSON-serialisable; reporting a reduced form')
        robot = dict(record=robot.get('record'), outcomes=str(robot.get('outcomes')),
                     note='the full summary could not be serialised; see robot/mission.json')
    return robot


def trajectory_csv(traj) -> str:
    """The cart trajectory as the CSV a pass writes beside its manifest."""
    return 't,cart_x\n' + '\n'.join(f'{t:.6f},{x:.6f}' for t, x in traj) + '\n'
