"""Dispatching the inspection robot from a live session, and folding what it recorded back in.

`MissionPhase` drives the robot itself -- its physics, its gait, its waypoints. This module is the
SESSION's side of a dispatch: starting and stopping the acquisition around it, pointing the
presentation camera at the robot, rebuilding the LiDAR's return processing so the walking robot is a
posed body, stepping the timeline while it is out, and writing what the mission recorded.

**The simulator never dispatches on its own alert.** It sends its alerts out and whoever acts on them
decides (the user's architecture). The decision is taken in the gateway, where fusion runs: the
inspection orchestrator (backend/inspection_host.py, orchestration/) asks the decision seat once the window
is sealed and sends the waypoints it chose; the interface's button is the operator answering that seat.
Either way it arrives at `start`.

**Two kinds of dispatch, and the difference is whether a pass is still recording.**

*During a pass* (the demonstration): nothing is restarted. The pass's writer, its captures and its
acquisition origin carry straight on through the mission, so the whole demonstration -- cart passing,
alert, robot walking, photographs, return to dock -- lands in ONE pass with ONE manifest and one
continuous acquisition clock (the user's decision, 2026-12-18). Only the LiDAR's return processing is
rebuilt. The cart also keeps moving to the end of its window: the alert that sent the robot out was
raised while the cart was still passing, and stopping it there would end the pass the recording belongs
to.

*After a pass* (from the interface, the cart already parked): that pass has written its manifest and
cannot be reopened, so the mission records into a writer of its own under the pass's directory, beside
mission.json and the PTZ frames.

**Why `cap.timed_update` and not a bare `app.update()`** while the robot is out: every sensor must keep
working, and acquisition hangs off that call -- the RGB and thermal writer callbacks fire inside it and
the LiDAR scans arrive through it. Driving the app directly left all nine instruments idle through a
mission, the five cameras included (2026-12-18).

Needs Isaac (it builds raycast contexts and drives the stage).
"""
from __future__ import annotations

import logging
import time
from dataclasses import replace

from portal_core import RunWriter, profiling
from portal_core.config import display_path
from portal_core.live.control import MISSION_COMPLETE, RUNNING, CommandRejected, next_state
from portal_core.runs.writer import new_pass_id
from sim import runtime as sim_runtime
from sim.acquisition.lidar.returns import ReturnProcessor
from sim.acquisition.plan import FLUSH_UPDATES, epoch_origin_ns

logger = logging.getLogger(__name__)


class MissionCoordinator:
    """The session's side of a robot dispatch. One instance per `LiveSession`, built in its constructor."""

    def __init__(self, session):
        self.session = session
        self.played_timeline = False   # this dispatch started the timeline, and pauses it when the robot is home

    # ---- starting -----------------------------------------------------------------------------------------------
    def start(self, *, save: bool, waypoints: list[str] | None = None) -> dict:
        """Dispatch the robot on this session's timeline. Returns what the ack reports."""
        from sim.liveview.mission_phase import MissionPhase

        s = self.session
        if s.mission is not None:
            raise CommandRejected('a mission is already running')
        # The robot's articulation gets its physics tensor views from timeline.play(); dispatched before
        # the timeline has ever run, the spawn fails with "Instance's physics tensor entity is not
        # valid" (measured 2026-12-18, straight from idle). Refused here rather than played behind the
        # operator's back: a pass is what establishes the epoch a mission records into, and starting one
        # is the operator's decision. The viewer disables the button on the same signal
        # (status.mission_ready), so this is the backstop, not the message the operator normally sees.
        if not s.timeline_has_played:
            raise CommandRejected('dispatch needs the timeline to have run: start a pass first '
                                  "(the robot's articulation gets its physics views from timeline.play)")
        # A mission's recordings belong to the pass that raised the alert: its images and mission.json
        # already go to runs/<pass_id>/robot/, and the user asked for the instrument data to land in the
        # same pass directory. Dispatched without a pass (straight from idle) it gets an id of its own,
        # so nothing is ever written without one.
        if s.pass_id is None:
            s.pass_id = new_pass_id()
        # A dispatch after the pass finds the timeline paused: _finish_pass pauses it. PhysX does not step a
        # paused timeline and the gait never recovers from one, so every waypoint timed out with the robot
        # standing still (measured 2026-12-21, the first dispatches the orchestrator sent after the window,
        # insp_20261221_065228 and _065729). Since the orchestrator decides after the window, this is now
        # the ordinary path, not the rare one: play it here and pause it again when the robot is home.
        # Unconditionally when no pass is recording, NOT on `not is_playing()`: the pause _finish_pass asked
        # for takes effect on the next update, so right after a pass is_playing() still reads True, the
        # play was skipped, and the pause then froze the robot at the dock (sim_probe mission-short
        # --after-pass, 2026-12-21: sim time stuck at 2.21 s for 400 updates). play() is queued after the
        # pause, so it wins.
        if not (s.pass_ is not None and s.cap.capturing):
            s.timeline.play()
            s.pacer.reanchor()
            self.played_timeline = True
        phase = MissionPhase(s, save=save, waypoints=waypoints)
        try:
            started = phase.start()             # rolls its own stage edits back if it raises
        except Exception:
            self.release_timeline()
            raise
        s.mission = phase
        self.switch_to_robot_view()
        try:
            self.start_capture(save=save)
        except Exception:                       # noqa: BLE001 - the physics must not outlive a failed dispatch
            logger.exception('[live] mission: starting the acquisition failed; closing the dispatch')
            s.mission = None
            s.continuous_mission = False
            s.cap.mission_mode = False
            # `capturing` is only cleared when the pass is NOT recording: a dispatch that failed during
            # a running pass must not stop the pass -- it recorded before the robot was asked for and
            # goes on recording after.
            if s.pass_ is None:
                s.cap.capturing = False
            phase.close()
            self.restore_view_after_mission()
            self.release_timeline()
            raise
        return dict(mission=started, pass_id=s.pass_id)

    def release_timeline(self) -> None:
        """Pause the timeline again if this dispatch started it: the session is back where the pass left it.

        Only after the robot is held at its dock again (MissionPhase.close), since a pause with the gait
        running freezes it."""
        if self.played_timeline:
            self.played_timeline = False
            if self.session.timeline.is_playing():
                self.session.timeline.pause()

    def start_capture(self, *, save: bool) -> None:
        """Begin acquisition for the mission: the nine instruments record while the robot walks.

        See the module docstring for the two cases this chooses between.
        """
        s = self.session
        cap = s.cap
        if s.pass_ is not None and cap.capturing:
            # The pass is still recording. Keep its writer, its origin and its captures exactly as they
            # are: restarting them here would cut the recording in two, which is what the user asked not
            # to happen. The cart also keeps moving to the end of its window -- _step still runs.
            s.mission_writer = None
            s.continuous_mission = True
            cap.returns = self._returns(raycast=self.mission_raycast())
            cap.mission_mode = True        # scans after the cart's window still belong to this recording
            # [USER 2026-12-20, plan A] The gantry is sealed by whoever ends the cart's window, not here.
            # A dispatch asked for mid-window is queued (sim/liveview/commands.py `_mission`) and reaches
            # this method only once the window has closed and session._dispatch_pending_mission has
            # sealed; a dispatch asked for after the window closed finds it sealed already. Sealing here
            # as well used to cut the recording short at the alert -- the defect plan A fixes -- and
            # _seal_recording is in any case idempotent, so this is one caller, not none.
            s._close_window()
            print(f'[live] mission acquisition continues inside {s.pass_id} '
                  f'(one pass, one manifest; saving={s.saving})', flush=True)
            return
        s.continuous_mission = False
        origin = epoch_origin_ns(sim_runtime.sim_now(), s.period_ns)
        writer = None
        if save:
            root = s.config.resources.writable(s.config.resources.output / s.pass_id / 'robot')
            root.mkdir(parents=True, exist_ok=True)
            writer = RunWriter(root, prefix='mission_')
        s.mission_writer = writer
        for sensor in s.sensors.values():
            sensor['writer'].scans.clear()
            sensor['writer'].empty = 0
        cap.returns = self._returns(raycast=self.mission_raycast())
        cap.origin_ns, cap.published = origin, {}
        # A mission dispatched after a pass opens a recording of its OWN under the pass directory, so the
        # seal the finished pass left behind must not silence it: this writer has not recorded anything yet.
        s._unseal_recording()
        cap.reset_step_time()
        cap.mission_mode = True            # no plan window: the mission runs until its state machine ends
        mission_id = writer.pass_id if writer is not None else f'mission_{s.pass_id}'
        if cap.rgb_capture is not None:
            cap.rgb_capture.start(writer, origin_s=origin * 1e-9, generation=s.generation,
                                  epoch=s.epoch, publisher=s.publisher, pass_id=mission_id)
        if cap.thermal_capture is not None:
            cap.thermal_capture.start(writer, origin_s=origin * 1e-9, generation=s.generation,
                                      epoch=s.epoch, publisher=s.publisher,
                                      defects=cap.cap['pass']['defects'], pass_id=mission_id)
        cap.capturing = True
        print(f'[live] mission acquisition started ({"saving to " + str(writer.dir) if writer else "not saved"})',
              flush=True)

    def _returns(self, *, raycast):
        """The LiDAR return-processing chain of this session, against a given raycast context."""
        s = self.session
        cap = s.cap
        return ReturnProcessor.from_config(cap.cap['lidar']['return_processing'], cap.cap['lidar'],
                                           cap.lidar_cfg, seed=s.config.runtime.seed,
                                           raycast=raycast, bodies=s.bodies)

    # ---- the view -----------------------------------------------------------------------------------------------
    def switch_to_robot_view(self) -> None:
        """Point the demonstration camera at the robot for the mission (the user's request, 2026-12-18).

        The configured views all frame the track; the dock is 3.9 m off to +Y and outside every one of
        them, which is why the robot could not be seen. A preset marked follow_robot travels with it.
        The operator's own view is remembered and restored when the robot comes home -- and if the
        operator changes the view during the mission, that choice stands: this only switches once.
        """
        s = self.session
        if s.free_cam is not None:
            return                                  # a free view is the operator's own; never overridden
        preset = next((n for n, p in s.pc['presets'].items() if p.get('follow_robot')), None)
        if preset is None or preset == s.preset:
            return
        s._preset_before_mission = s.preset
        s.preset = preset
        s._set_pose(s.cart_x)
        print(f'[live] presentation view -> {preset} (following the robot)', flush=True)

    def restore_view_after_mission(self) -> None:
        """Put the demonstration camera back where the operator had it, if it is still on the robot."""
        s = self.session
        before = s._preset_before_mission
        s._preset_before_mission = None
        if before is None or s.free_cam is not None:
            return
        if not s.pc['presets'].get(s.preset, {}).get('follow_robot'):
            return                                  # the operator moved on during the mission; leave it
        s.preset = before
        s._set_pose(s.cart_x)
        print(f'[live] presentation view -> {before} (robot home)', flush=True)

    # ---- the LiDAR ----------------------------------------------------------------------------------------------
    def mission_raycast(self):
        """The raycast context for a mission: the robot as a posed body, not static geometry.

        The session's standing context bakes the robot in where it stands at its dock, which is right
        for a pass and wrong the moment it walks -- its returns would pile up at the dock. Here the same
        meshes are collected in the robot's own frame and placed per ray from the pose the mission
        records each update. Everything else (the room, the cart) is unchanged.

        Returns the standing context unchanged if the robot is not raycast at all (no re-cast
        configured, or no robot), so a mission still records on a scene without one.
        """
        s = self.session
        base = s.raycast
        if base is None or not s.config.robot.enabled:
            return base
        mission = s.mission
        if mission is None:
            return base
        try:
            from sim.acquisition.lidar.raycast import SceneRaycaster
            from sim.scene_builder.robot.robot_assets import robot_visual_paths
            cap, stage = s.cap, s.stage
            root = cap.paths.robot_body()
            body_paths = [root + sub for sub in
                          robot_visual_paths(s.config.resources.repo / s.config.robot.asset)]
            cart_on = s.plan.cart_present
            rc = SceneRaycaster(stage, cap.cap['lidar']['replace_static_roots'],
                                cap.paths.cart_component if cart_on else None, s.plan.cart_x(0.0),
                                device=s.config.runtime.gpu_device,
                                body_paths=body_paths,
                                body_to_world_now=mission.body_pose_now())
            ctx = replace(base, raycaster=rc, body_pose=mission.body_pose_at)
            print(f'[live] mission: LiDAR re-cast with the robot as a posed body '
                  f'({rc.body.n} triangles over {len(rc.body_paths)} prims)', flush=True)
            return ctx
        except Exception:  # noqa: BLE001 - a mission must still record if this cannot be built
            logger.exception('[live] mission: building the posed-body raycast failed; '
                             'the robot stays static for the LiDAR')
            return base

    # ---- stepping -----------------------------------------------------------------------------------------------
    def step(self) -> None:
        """One timeline update while the robot is out: physics and acquisition run, then the mission advances.

        The presentation view goes on at the pass's own rate. It used to stop at the dispatch and stand still for
        the whole mission (measured 2026-12-22: no frame in 136 s of wall time).
        """
        s = self.session
        with profiling.get().span('mission_step', cat='sim'):
            p = s.pass_ if s.continuous_mission else None
            if p is not None and p['updates'] < p['n_updates']:
                with profiling.get().span('pose', cat='sim'):
                    s._set_pose(s.plan.cart_x(s._sim_t() + s.plan.dt))
            s.presentation.follow_robot()
            s.cap.timed_update(s.app.update)
            if s.mission.updates % s.frame_every == 0:
                t0 = time.perf_counter()
                s._grab_frame(playing=True)
                s.cap.step_time['presentation_s'] += time.perf_counter() - t0
            if p is not None:
                s._note_cart(s._sim_t())
                if p['updates'] < p['n_updates']:
                    p['traj'].append((s._sim_t(), s.cart_x))
                    p['updates'] += 1
                else:
                    p['flush'] += 1
                    s._close_window()
            if s.mission is not None and not s.mission.step():
                self._finish(p)

    def _finish(self, p) -> None:
        """The robot came home: close the phase, fold its summary in and decide what the pass does next."""
        s = self.session
        continuous = s.continuous_mission
        summary = s.mission.close()
        s.mission = None
        summary['acquisition'] = self.finish_capture()
        s._note_mission(summary)
        # Kept for the manifest: this pass is written further down (or back in the RUNNING branch), by
        # which time the mission object is gone. [USER 2026-12-20] Without it the manifest of a pass
        # that carried a whole dispatch said nothing about the robot at all.
        # Only for a dispatch inside its pass: one after the pass has a writer and a record of its own, and
        # keeping it here would fold this robot into the NEXT pass's manifest.
        if continuous:
            s.last_mission_summary = summary
        self.restore_view_after_mission()
        self.release_timeline()
        s.state = next_state(s.state, MISSION_COMPLETE)
        print(f'[live] mission over: {summary.get("outcomes")}'
              f'{"; " + summary["failure"] if summary.get("failure") else ""}', flush=True)
        # The demonstration's one pass is written HERE: the loop's RUNNING branch, which normally writes
        # it, is not reached from MISSION. Only once the CART is also done -- the robot walking for
        # minutes outlasts the cart's ~75 s window, so this is what happens; but a robot that came home
        # first must not cut the cart's pass short, so the pass goes back to RUNNING and the loop
        # finishes it the ordinary way.
        if continuous and s.pass_ is not None:
            p = s.pass_
            if p['updates'] >= p['n_updates'] and p['flush'] >= FLUSH_UPDATES:
                _, error = s._finish_pass('completed')
                if error:
                    print(f'[live] {s.pass_id}: pass written with errors: {error}', flush=True)
            else:
                s.state = RUNNING
                s.pacer.reanchor()
                print(f'[live] {s.pass_id}: robot home; the cart finishes its window '
                      f'({p["updates"]}/{p["n_updates"]} updates)', flush=True)
        s._publish_status(force=True)

    # ---- finishing ----------------------------------------------------------------------------------------------
    def finish_capture(self) -> dict:
        """Stop the mission's acquisition and write what it recorded. Never raises: the session survives.

        An unsaved dispatch still stops the captures so their threads drain and their counters close; it
        simply has no writer to hand them.
        """
        s = self.session
        cap = s.cap
        if s.continuous_mission:
            # The recording is the pass's and the pass is still open: the robot coming home does not end
            # it. Leave `capturing`, the writer and the captures alone; the pass writes its one manifest
            # when the cart's window is done, covering the whole demonstration. Only the posed-body
            # return processing goes, because the robot is parked again.
            s.continuous_mission = False
            cap.mission_mode = False
            cap.returns = self._returns(raycast=s.raycast)
            print(f'[live] mission over inside {s.pass_id}; the pass keeps recording', flush=True)
            return dict(continuous=True, pass_id=s.pass_id, written=None)
        cap.capturing = False
        cap.mission_mode = False
        cap.returns = None            # the posed-body context belongs to this mission only
        out: dict = {}
        try:
            streams, diagnostics = {}, {}
            for name, capture in (('rgb', cap.rgb_capture), ('thermal', cap.thermal_capture)):
                if capture is None:
                    continue
                try:
                    errors = capture.finish(streams, diagnostics)
                    if errors:
                        out.setdefault('errors', []).extend(errors)
                except Exception as exc:  # noqa: BLE001 - one capture must not lose the other's data
                    logger.exception('[live] mission: finishing the %s capture failed', name)
                    out.setdefault('errors', []).append(f'{name}: {type(exc).__name__}: {exc}')
            writer = s.mission_writer
            if writer is not None:
                scan_streams, scan_diag = cap._write_scans(writer, s.sensors, s.devices)
                streams.update(scan_streams)
                diagnostics.update(scan_diag)
                # No pass_id here: the writer adds its own, and passing it twice raised TypeError on every saved
                # dispatch after a pass (sim_probe --after-pass kit.log, Codex review 2026-12-21).
                path = writer.finish(dict(streams=streams, devices=s.devices,
                                          capture_diagnostics=diagnostics,
                                          of_pass=s.pass_id, kind='mission',
                                          calibration=s.calibration))
                out['written'] = str(path)
                print(f'[live] mission acquisition written: {display_path(path, s.root)}', flush=True)
            else:
                out['saved'] = False
        except Exception as exc:  # noqa: BLE001 - the loop and the control channel must survive
            logger.exception('[live] mission: writing the acquisition failed')
            out['error'] = f'{type(exc).__name__}: {exc}'
        finally:
            s.mission_writer = None
        return out
