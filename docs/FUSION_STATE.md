# Fusion handoff | Rail Cart Inspection Portal

2026-12-11 · Revision 3 · Viewer and Fusion Lab planned · Scene-only implementation baseline · Source: user-supplied CLAUDE.md. Repository inspected and scene rebuilt with previews on 2026-12-11 (see session log). Git repository initialized the same day.

## Start here

Read CLAUDE.md and docs/SENSOR_FUSION.md. Check the current working tree and the latest user request. Preserve the user's scope. The capture, real-time simulation and viewing tools were deliberately removed on 2026-12-11. Do not recreate them during documentation or scene-only work. Viewer and Fusion Lab are now core product goals. Rebuild capabilities incrementally when implementation is requested. No prior viewer code is assumed to exist.

## Decisions to preserve

- Exactly seven instruments: lidar_left, lidar_right, thermal_left, thermal_right, acoustic_left, acoustic_right and rgb_top. The presentation view is separate.
- Left is +Y and right is −Y. Use measured asymmetric mounting geometry. Acoustic arrays are shifted upstream by 0.16 m on both sides. Runtime parameters come from YAML.
- Display uses the moving splat cart. Test uses the fitted mesh. Reuse one pass plan across separate scans or processes. Use float64 simulation seconds. Local files are the durable data source. A local gateway may serve previews and controls.
- Windows 11, RTX 5080 16 GB, Isaac Sim 6.2. Use PowerShell and the installation in ISAAC_SIM_DIR. Check 6.2 APIs before implementing changes.
- Keep the generator and evaluator separate from inference. No defect labels or exact moving object positions in fusion.

## Existing work reported by the user

| Item | Location or status |
|---|---|
| Scene builder | scripts/scene.py generates assets/portal_scene.usd and assets/portal_scene.json |
| Source handling | scripts/gs_edit.py preserves assets/source/projectroom/ and writes derived assets under assets/lab/ |
| Viewpoints | scripts/presentation.py and config/presentation.yaml |
| Preview | preview/scene/ regenerated 2026-12-11: 8 static frames (display rgb_top, test rgb_top, 2 thermal, 4 presentation presets), no anomalies. Generated output, git-ignored; results also recorded in assets/portal_scene.json `preview` |
| Cart geometry | config/cart_model.yaml. Reported average silhouette IoU 0.88. Mesh side plate and incomplete splat tread differ |
| Data pipeline | Future work. No verified seven-stream capture, synchronization results or defect scores supplied |

## Isaac Sim 6.2 observations to retest

These are project observations from earlier experiments. Confirm them against the current installation.

- Check stage startTimeCode < endTimeCode. The scene builder reportedly sets the range.
- Previously the GenericModelOutput writer with simulation_app.update() produced LiDAR returns. Mixing rep.orchestrator.step with update caused missing output or double time advances. Check camera annotators separately with and without the writer.
- LiDAR clock continued across timeline resets. Prefer monotonic stepping and record a separate origin per scan. Check actual per-point timestamp units and ring availability.
- Confirm nearRangeM and minDistBetweenEchosM overrides of 0.3 m from config/sensors.yaml. Eleven of 64 rings below approximately −26° previously returned no hits. Cause unresolved. Compare with a controlled target before relying on coverage results.
- Per-frame render variant switching caused slow frames and unwanted splat returns. Warm up display until display_cart is visible. Verify the test pass excludes splats. Reconfirmed 2026-12-11: after a switch to display the splat needed 32–117 renders (varies run to run) before display_cart appeared; with only 8 attempts the frame stays uniform grey (mean 168). Capture code must wait on display_cart, not a fixed count.

## Open decisions

RGB lens and distortion calibration, final acoustic array geometry, OS0 scan profile, normal and abnormal component temperatures, and swept-envelope tolerances remain open. Record provisional values as provisional. Do not silently promote them to purchasing or acceptance requirements.

## Viewer and Fusion Lab delivery status

All items below are pending. See docs/SENSOR_FUSION.md sections 7–10 for the contract. M stages describe sensing progress and V stages describe the user interface. Record both independently.

| Stage | Pending proof |
|---|---|
| V0 · Inventory | Inspect M0 assets, available runs, timestamps, web code and rendering environment. Identify missing sources |
| V1 · Overview and Sensors | Open one recorded pass, show actual presentation frames and per-device health, seek, pause, step and report missing channels |
| V2 · Fusion Lab | Use M1 scans to compare left-only, right-only and merged clouds at a shared time. Save and rerun a comparison |
| V3 · Multi-modal analysis | Verify RGB, thermal, acoustic overlays and component evidence on M2–M4 data. Exercise reconstruction, tracking, calibration and alert drill-down |
| V4 · Live and Experiments | Verify headless controls, reconnection, reset isolation, real vs replay badges and reproducible M5 experiments. Benchmark concurrent rendering separately |

### Next Viewer task

When asked to implement the viewer, inspect the existing tree first. If no usable run exists, capture a short pass using the existing scene and deterministic plan. Start with a recorded presentation track and dual LiDAR. If only static previews exist, expose them as previews. Document missing capture capabilities. Do not substitute screenshots for recorded sequences.

### Evidence for each handoff

Record commit or changed paths, run ID, plan hash, calibration revision, render pass, source mode, selected sensors, algorithm version, sample times, measured rates, dropped frames, A/B outputs, saved experiment path, checks performed and the next failing test. Never invent identifiers. If simultaneous live display and test rendering exceeds the GPU budget, retain sequential replay and report measurements.

## Scene command

For the next requested scene task, check current YAML and scene metadata against the seven frames. For a requested fusion implementation, begin with M0 and a dual-LiDAR observability test before building a full pipeline. In PowerShell, the existing scene command from the project root is:

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" scripts\scene.py
```

Running the builder may regenerate assets. Review the existing outputs first. Report the actual command, paths, results, sensor counts, timestamp ranges, anomalies and any unavailable channels. Mark untested checks pending.

## Session log

- 2026-12-11 — M0 housekeeping. Scope: repo review, git, scene rebuild, doc consistency.
  - Git initialized on main. Ignored: assets/source/ (240 MB 3DGS, sha256 in assets/lab/*.json), assets/lab/*.usdc (derived by gs_edit.py), runs/, preview/, wip/. .gitattributes pins LF and marks USD/NPY/PNG binary.
  - Found assets/portal_scene.json config hashes stale for portal, sensors, cart_model and lab_room (YAML edited one minute after the build). Rebuilt with `& E:\App\Isaacsim\python.bat scripts\scene.py`: all five hashes now match. Clearance rows and sensor poses unchanged, no intrusions or overlaps, so the edits did not change geometry.
  - First rebuild: display rgb_top and presentation overview were uniform grey because the splat had not streamed in within 8 attempts. Fixed scripts/scene.py preview: display-pass shots now take cheap 1-subframe renders until the expected class appears (new `--splat-max-renders`, default 200), then one full-quality render. Second rebuild: all 8 previews pass (display rgb_top 40 renders, display_cart 29.1 % of frame). Static scene only, sim time 0.0 s, one frame per camera; no LiDAR or acoustic output in this script.
  - CLAUDE.md cart geometry aligned with YAML: side frame 0.610 (0.587 was the proxy plate), 0.760 with wheels (measured p1–p99 0.737), wheelbase 0.532, tread diameter 0.228. Removed stale live_sim.py reference in scripts/presentation.py.
  - Environment: the user-level ISAAC_SIM_DIR is `E:\App\IssacSim` (typo, does not exist); the install is E:\App\Isaacsim. Not changed; commands used the direct path.
  - Still missing: config/temperatures.yaml, docs/Inspection_Portal_Architecture_Generic.docx, any runs/. Splat wheels in overhead RGB look doubled (residual dark tread left in the room splat). Next: M1 dual-LiDAR empty and moving pass.

- 2026-12-11 — Revision 3 added Web Viewer, Fusion Lab, eight workspaces, replay and live behavior, comparison rules and V0–V4 acceptance checks to CLAUDE.md and both docs. Documentation only. No UI, capture code or simulator run delivered.

- 2026-12-11 — Documentation aligned to the seven-instrument layout. No simulator execution or repository changes verified. Next checkpoint depends on the requested scope.

For each subsequent session record date, user scope, decisions, changed paths, commands, evidence, limitations and next action. Refresh current status and preserve unresolved issues until reproduced or closed with evidence.
