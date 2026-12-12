# Fusion handoff | Rail Cart Inspection Portal

2026-12-11 · Revision 5 · Viewer and Fusion Lab planned · Scene-only implementation baseline · Baseline from the user’s project notes and V4 design. The scene implementation has now been inspected and run on the installed Isaac Sim 6.2.0 rc.14; see the dated implementation evidence below.

## Start here

Follow [AGENTS.md](../AGENTS.md). See [PROJECT_SPEC.md](PROJECT_SPEC.md) for scope and [SENSOR_FUSION.md](SENSOR_FUSION.md) for architecture. Check the current working tree and the latest user request. Preserve the user's scope. The capture, real-time simulation and viewing tools were deliberately removed on 2026-12-11. Do not recreate them during documentation or scene-only work. Viewer and Fusion Lab are now core product goals. Rebuild capabilities incrementally when implementation is requested. No prior viewer code is assumed to exist.

## Decisions to preserve

- Exactly seven instruments: lidar_left, lidar_right, thermal_left, thermal_right, acoustic_left, acoustic_right and rgb_top. The presentation view is separate.
- Left is +Y and right is −Y. Use measured asymmetric mounting geometry. Acoustic arrays are shifted upstream by 0.16 m on both sides. Runtime parameters come from YAML.
- **Single Pass** is the selected architecture. Retain a stationary 3DGS lab with the original cart removed. One measured, editable mesh cart supplies all moving geometry for RGB, presentation, LiDAR, thermal synthesis and acoustic source positioning. One Isaac Sim process, one stage, one time origin and one traversal per acquisition. The cart splat is an offline reference only.
- Use float64 simulation seconds. Local files are the durable data source. A local gateway may serve previews and controls.
- Windows 11, RTX 5080 16 GB, Isaac Sim 6.2. Use PowerShell and the installation in ISAAC_SIM_DIR. Check 6.2 APIs before implementing changes.
- Keep the generator and evaluator separate from inference. No defect labels or exact moving object positions in fusion.

## Migration checklist · all pending

The user chose this architecture to reduce duplicate work. The existing scene code may still use legacy variants. Inspect before editing. A design change does not establish runtime support.

1. **M0 / V0** — Inventory scene.py, gs_edit.py, cart_model.yaml, sensor bindings and existing USD paths. Preserve sources. Check for static tread at the original cart position, duplicated rails, portal and legacy sensors.
2. Compose a cleaned background and exactly one mesh cart. Verify only one moving silhouette and one set of component transforms. Remove dependencies on the old display_cart warm-up condition. Preserve presentation presets.
3. Replace solid side plates with open trusses and complete the wheels, axles, bearings and small details. Capture original reference views before tuning UVs and PBR. Preserve the dimensions and compare held-out views using the protocol in section 3 of SENSOR_FUSION.md.
4. **M1 / M2** — Inspect empty track and stationary targets for both scanners. Compare background-on and diagnostic background-off observations. Check near-field loss, ghost returns and the unresolved lower rings. Confirm a single traversal provides RGB and both clouds with compatible times.
5. **M3 / M4** — Generate thermal and acoustic observations from that same run. Validate all seven streams, one known structural change, an isolated heat event and an isolated sound event. Test that switching presentation views leaves perception unchanged.
6. **M5 / V4** — Benchmark the two workload profiles individually. Save wall time, real-time factor, peak VRAM, measured Hz, frame loss and p95 latency. Report incomplete streams and any known visual or geometric discrepancy.

**Earlier documentation-only evidence:** No new mesh, matched renders, point clouds, GPU benchmark or simulator execution was produced by this documentation update. The 0.88 historical silhouette IoU is a baseline reported by the user. Visual equivalence and real-time performance are unverified.

## Existing work reported by the user

| Item | Location or status |
|---|---|
| Scene builder | scripts/scene.py generates assets/portal_scene.usd and assets/portal_scene.json |
| Source handling | scripts/gs_edit.py preserves assets/source/projectroom/ and writes derived assets under assets/lab/ |
| Viewpoints | scripts/presentation.py and config/presentation.yaml |
| Preview | preview/scene/ contains checks for the render variants |
| Cart geometry | config/cart_model.yaml. Reported average silhouette IoU 0.88. Mesh side plate and incomplete splat tread differ |
| Data pipeline | Future work. No verified seven-stream capture, synchronization results or defect scores supplied |

## Isaac Sim 6.2 observations to retest

These are project observations from earlier experiments. Confirm them against the current installation.

- Check stage startTimeCode < endTimeCode. The scene builder reportedly sets the range.
- Previously the GenericModelOutput writer with simulation_app.update() produced LiDAR returns. Mixing rep.orchestrator.step with update caused missing output or double time advances. Check camera annotators separately with and without the writer.
- LiDAR clock continued across timeline resets. Prefer monotonic stepping and record a separate origin per scan. Check actual per-point timestamp units and ring availability.
- Confirm nearRangeM and minDistBetweenEchosM overrides of 0.3 m from config/sensors.yaml. Eleven of 64 rings below approximately −26° previously returned no hits. Cause unresolved. Compare with a controlled target before relying on coverage results.
- The old per-frame variant switch was slow and produced unwanted splat returns. Keep a fixed scene, prewarm the room and verify mesh observations. Distinguish legitimate room returns from contamination in the travel corridor.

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
| V4 · Live and Experiments | Verify headless controls, reconnection, reset isolation, real vs replay badges and reproducible M5 experiments. Measure one active presentation preset and full sensor load |

### Next Viewer task

When asked to implement the viewer, inspect the existing tree first. If no usable run exists, capture a short pass using the existing scene and deterministic plan. Start with a recorded presentation track and dual LiDAR. If only static previews exist, expose them as previews. Document missing capture capabilities. Do not substitute screenshots for recorded sequences.

### Evidence for each handoff

Record commit or changed paths, run ID, plan hash, calibration revision, scene and asset hashes, source mode, selected sensors, algorithm version, sample times, measured rates, dropped frames, A/B outputs, saved experiment path, checks performed and the next failing test. Never invent identifiers. If the GPU budget is exceeded, reduce presentation and preview load first. Log any capture changes. Do not add a second traversal to fill missing streams.

## Scene command

For the next requested scene task, check current YAML and scene metadata against the seven frames. For a requested fusion implementation, begin with M0 and a dual-LiDAR observability test before building a full pipeline. In PowerShell, the existing scene command from the project root is:

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" scripts\scene.py
```

Running the builder may regenerate assets. Review the existing outputs first. Report the actual command, paths, results, sensor counts, timestamp ranges, anomalies and any unavailable channels. Mark untested checks pending.

## Handoff template

Copy this block for the next development session. Use actual evidence and leave unavailable checks marked pending.

- Date and task / working branch or revision if known
- Changed paths and decision rationale
- Commands run, outcomes and artifact locations
- Pending checks, blockers and one next action

## Session log

- 2026-12-11 — Frozen cart and repository structure plan (user request: "freeze the current cart; keep cart_refinement.py and cart_model.yaml for later edits; structure management for the implementation plans").
  - scene.py now references assets/cart/rail_cart.usd (portal.yaml cart.asset) under /World/Cart/test by default; `--rebuild-cart` regenerates from cart_model.yaml + cart_refinement.py, overwrites the asset and references it the same way. The asset stores input hashes (customLayerData portal_sim:cart_sources); a normal build prints a drift warning when they differ (tested by appending a comment to cart_model.yaml, then restored). Scene layer records portal_sim:cart mode and cart asset hash. audit_scene.py creates reports/ if missing.
  - Evidence: `--rebuild-cart` regenerated 28 textures byte-identical to the previous ones; frozen build left the asset hash unchanged; frozen vs previous comparison mean depth IoU 0.8877 → 0.8878, MAE 37.12 → 37.15, SSIM 0.4153 → 0.4154 (render noise); audit passed (61 meshes, 28 texture bindings); build checks clean. preview/ and preview/comparison/ refreshed from the frozen build.
  - New docs/PROJECT_STRUCTURE.md: layer/import rules (only sim/ and tools/ import Isaac; fusion and gateway never read truth), target layout (sim/, synth/, portal_core/, fusion/, evaluation/, gateway/, viewer/, tools/, experiments/, tests/), stage order M0 → M1 → V0/V1 → M2 → V2 → M3 → M4 → V3 → M5/V4, version-control policy. Routing added to AGENTS.md and PROJECT_SPEC; pointer in SENSOR_FUSION §6. Plan only: scripts/ is unchanged until the first M1 commit; config/temperatures.yaml is still missing.
  - Next: commit the staged work on branch cart-refinement when the user asks; first implementation step is M1 (repo move, capture.yaml, LiDAR-only capture, run I/O).

- 2026-12-11 — Cleanup and viewer (user request). scripts/open_scene.py now hides scene.camera_hidden_paths in the session layer only: Isaac Sim's interactive viewport ignores primvars:hideForCamera (all 14 proxy Gprims carry it in portal_scene.usd), offline RTX renders honour it. Toy test (wip/explore/hide_for_camera_test.py lidar invisible): visibility=invisible gives 0 OS0 LiDAR returns (hideForCamera: 16328), so the scene file keeps hideForCamera; user decided not to change it. Deleted at user request: assets/portal_scene_legacy.usd (display + test carts, render_pass variant), portal_scene_phase1.usd, portal_scene_iteration1.usd, preview/phase1/, preview/iteration1/, preview/iteration2/, their reports logs, scripts/reconstruct_cart.py (wrapper of scene.main), stray ucode.elf. preview/baseline/ is kept (scene.py reads scene_metadata.json) but its legacy comparison can no longer be regenerated; reports/cart_reconstruction.md updated accordingly. Then also removed scripts/summarize_scene.py (summarised the non-regenerable legacy baseline into reports/) and scripts/benchmark_scene.py (carried a dead --legacy-pass option; never re-run after the bake/lighting changes) — no scene benchmark currently exists; config/rendering.yaml kept for its workload targets. reports/ is now git-ignored (local evidence only); doc links into reports/ resolve only on this machine.

- 2026-12-11 — Step 3 (comparison masks) and scene lighting rebalance (user request). Changed scripts/validate_cart.py, config/cart_validation.yaml, config/portal.yaml, config/cart_model.yaml, docs/SENSOR_FUSION.md; regenerated cart textures, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/ (old comparison files removed first).
  - Reference debris: cart-only GS holds rusty rail remnants (all 104 splats below z 0 are orange, down to z −0.12, |y| 0.37–0.45, |x| up to 0.396). validate_cart.py now hides, by session-layer opacity override (source file untouched), splats below the flange bottom − 1 cm (72) and splats below bolster.web_z[0] − 1 cm outside the wheel solids + 2 cm (74): 146 of 12473. Rule uses the configured envelope only, not distance to the mesh.
  - Foreground masks: mask_source: depth (finite distance_to_image_plane; both GS particle field and mesh write depth, probed on top/frame). The old difference mask failed once the dome brightened: the comparison background equals the dome colour and matched the pale top plate (top IoU 0.78 → 0.69 under the new lights).
  - Lighting: GS radiance is view-independent soft indoor light. With dome 300 / sun 1200 the per-view GS/mesh linear-luminance ratio (wip/explore/light_calib.py) spread was log-std 0.30 (paint) / 0.48 (wheel), rear views 2× darker. Tried 600/300 (0.14 / 0.25) and 750/0 (0.11 / 0.26); kept 600/300 for some directional shading. Re-calibrated albedo by the median ratio: paint 0.86 → 0.78, cover 0.80 → 0.72, wheel R 0.20 → 0.167. After: paint ratio median 0.95, spread 0.107; wheel 1.01, spread 0.257.
  - Evidence (same depth masks applied to both render sets, wip/explore/remetric.py): mean MAE 40.04 → 37.12, mean SSIM 0.397 → 0.415, improved in 11 of 17 views (rear 51.2 → 39.4, rear_right 49.4 → 38.7); worse in left, right, top, wheel_low, bearing, frame (the old sun favoured them). Depth-mask IoU mean 0.888, worst top 0.832, best bearing 0.928 (geometry only, not comparable with earlier numbers). Build checks clean; audit passed (61 meshes, 28 texture bindings).
  - Limits/unverified: steel, nut, fastener, green and button albedos were not re-calibrated for the new lights. The lighting change affects all presentation and RGB/thermal-view renders; LiDAR is unaffected. config/portal.yaml line 74 states hidden prims are absent from semantic segmentation, which conflicts with the earlier session note that segmentation still labels rail/portal — not re-checked here. Wheel web baked texture has a hard-edged dark patch (bearing view), not yet fixed.
  - Next: fix the wheel-web hard edge in the bake; re-calibrate small-part albedos if close-ups matter; re-check semantic segmentation of camera-hidden prims.

- 2026-12-11 — Step 2 of the appearance follow-up: wheel colour and axle-end nut (user request). Changed config/cart_model.yaml, scripts/cart_refinement.py; regenerated cart textures, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/.
  - Measured first (wip/explore/wheel_color_stats.py on comparison renders, wip/explore/nut_splats.py, boss_grid.py, nut_pixels.py). Wheel: the mesh was not too dark; it rendered brighter and pinker than the GS in sun-facing views (median sRGB 120,30,31 vs 92,15,11). Axle end: splats beyond the bearing cap stay within r ≤ 0.017 (washer + hex nut size matches) and the cap layer reaches r ≈ 0.030 → nut, washer and cap geometry left unchanged; in the bearing view the mesh nut is darker than the GS (152 vs 179), so its colour was also left unchanged.
  - Changes: wheel albedo [0.24,0.025,0.024] → [0.20,0.006,0.005] (roughness 0.50 kept; 0.30 tried, no net gain). Bake gained reconstruction.appearance.bake.luminance_ratio_categories: [wheel] (one luminance ratio per texel; the per-channel ratio is unstable when the reference G/B ≈ 0). Luminance mode for the body was tried and rejected: it removed the GS warm tint and raised top/rgb_top MAE.
  - Evidence (17 views, vs the step-1 bake): mean MAE 38.59 → 38.66, mean SSIM 0.403 → 0.408, mean IoU 0.754 → 0.759; wheel-dominated views improved (bearing MAE 38.8 → 36.7, wheel_low 42.8 → 41.1); rendered wheel G/B 30 → 17–19 (GS 5–16). Albedo 0.14 matched sun-facing views exactly but made shadow-side wheels too dark (mean MAE 39.30). Build checks clean; audit passed (61 meshes, 28 texture bindings).
  - Limit found: the GS is view-independent soft-lit radiance, while the mesh is lit by the scene sun (portal.yaml sun 1200 vs dome 300). Shadow-side views still render wheels darker than the GS (median R 65 vs 112). No single albedo fixes both sides; balancing scene lighting (sun/dome ratio) is the remaining lever and would affect all presentation/sensor renders and the paint calibration.
  - Next: step 3 (mask GS floor debris out of the reference mask), then decide whether to rebalance scene sun/dome lighting.

- 2026-12-11 — 3DGS colour baked into cart textures (user request: step 1 of the appearance follow-up). Changed scripts/cart_refinement.py, config/cart_model.yaml; regenerated assets/cart/textures/ (28 PNG, ≤512×1024), assets/cart/appearance.json, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/.
  - Method: per-mesh box-projection UV atlas (faces grouped by dominant outward normal, connected charts, shelf-packed, 2 mm texel, face-varying st). Each texel samples the cart-only splats as opacity-weighted anisotropic Gaussians (scale + orientation, +3 mm blur, splats > 3 mm behind the outward surface ignored). Texture = photo-calibrated base albedo × (GS DC colour / category median), clipped to [0.35, 1.6], blended by coverage confidence; texels within 6 mm of modelled details (screws, nuts, button, axle) keep the base colour. Categories paint, cover, wheel, green; wheel tread subset now uses its wheel's baked material. All parameters under reconstruction.appearance.bake.
  - frame_fasteners moved to the GS dark clusters on the +Y outer face: x ±0.066 (was ±0.075), z 0.085/0.234 (was 0.083/0.225); the old top row produced grey halos in the bake.
  - Evidence (validate_cart.py, same 17 cameras, before → after): mean union MAE 39.33 → 38.59 (lower in 16 of 17 views; trackside 33.6 → 33.9), mean SSIM 0.393 → 0.403 (higher in 16 of 17; bearing unchanged), mean IoU 0.7606 → 0.7541. The IoU drop is concentrated in presentation_overview (0.765 → 0.667, ~6000 px): textured grey panel regions fall under the empty-render difference threshold; geometry otherwise unchanged. Build checks clean; audit passed with 61 meshes and 28 texture bindings.
  - Limits: DC radiance includes lab lighting/occlusion, so baked shading is partly double-counted (clipped). Coverage is 0.3–0.8 per part; unobserved faces (inner webs, wheel backs) stay at base colour. Wheels look blotchier than the glossy GS wheels. RGB sensor streams not captured.
  - Next: step 2 (wheel gloss/brightness, smaller axle-end nut) and step 3 (mask GS floor debris out of the reference mask so IoU reflects the cart only).

- 2026-12-11 — Photo-guided cart refinement and camera-hidden proxies (user request, one lab photo). Changed config/cart_model.yaml, config/portal.yaml, config/lab_room.yaml, scripts/cart_refinement.py, scripts/scene.py, docs/PROJECT_SPEC.md; regenerated assets/lab/projectroom_gs_cleaned.usdc, assets/portal_scene.usd/.json, assets/cart/rail_cart.usd, preview/final_scene/, preview/comparison/.
  - Cart: wheels fully dark-red incl. tread (GS wheel-top DC colour is red; grey-steel tread hypothesis dropped); crease-aware wheel normals remove the false dome look; axle-end washer + hex nut, axle collars; side-frame window narrowed to x ±0.05, z 0.10–0.18 from a 1 cm splat occupancy map; electronics board flush to 0.442; roof wing nuts at (±0.070, ±0.340), 13 mm tall, red e-stop at (-0.005, 0.119) from splat clusters; black knob at (0.004, -0.238) is photo-only, low confidence. Uniform PBR per category (aluminium, cover, red paint, steel, zinc, PCB); GS-derived textures disabled via appearance.textured_categories.
  - Evidence (validate_cart.py, same cameras): mean IoU 0.7606 vs 0.7518 before; union MAE lower in 14 of 17 views. Grey aluminium at 0.66 dropped the mask (body ≈ comparison background) — a metric artefact, avoided by the brighter finish matching the GS. Audit passed: 61 cart meshes, 0 texture bindings, 7 frames. Mesh bbox 0.769 × 0.941 × 0.276 m (nuts now protrude to |y| 0.4705, within splat extent 0.484).
  - Rendering: /World/Rails, /World/Portal/frame, /World/Portal/sensors Gprims (14) carry primvars:hideForCamera. Isaac Sim 6.2 toy test (wip/explore/hide_for_camera_test.py): hidden wall absent from RGB, OS0 RTX LiDAR still returned 16328 points from it. GS cleanup now removes only retired sensors (boxes trimmed inside pillar faces); rails and portal are shown by the GS. Semantic segmentation still labels hidden rail/portal prims.
  - Unverified: LiDAR duplicate returns from restored GS rails/portal (GS–LiDAR interaction still inconclusive); GS rail tops differ by ±0.7 cm from the mesh rail plane; bolster web opening seen as a dark triangle in GS, cables and handle not modelled; new sensors have no visible model in camera views.

- 2026-12-11 — V5 moved the V4 project brief into docs/PROJECT_SPEC.md and introduced one shared workflow in AGENTS.md with a Claude Code compatibility import. Updated references in both technical documents. Documentation only. M0 / V0 still pending.

- 2026-12-11 — Revision 4 supersedes the split acquisition plan. Updated CLAUDE.md, docs/SENSOR_FUSION.md and docs/FUSION_STATE.md for a 3DGS lab, one high-fidelity mesh cart and Single Pass. Viewer and Fusion Lab remain in scope. Next implementation checkpoint is M0 / V0.

- 2026-12-11 — Revision 3 added Web Viewer, Fusion Lab, eight workspaces, replay and live behavior, comparison rules and V0–V4 acceptance checks to CLAUDE.md and both docs. Documentation only. No UI, capture code or simulator run delivered.

- 2026-12-11 — Documentation aligned to the seven-instrument layout. No simulator execution or repository changes verified. Next checkpoint depends on the requested scope.

For each subsequent session record date, user scope, decisions, changed paths, commands, evidence, limitations and next action. Refresh current status and preserve unresolved issues until reproduced or closed with evidence.


## Scene implementation evidence ? 2026-12-11

Implemented and rendered the Single Pass stage, preserving the newly reorganized AGENTS/PROJECT_SPEC document routing and unrelated working-tree changes. No commit or publication was made.

- Production: one `/World/Cart/test` mesh subtree, no `display` cart, no render-pass variants, registered cleaned GS lab, mesh rig, seven unchanged mounting frames and an independent presentation camera. Build assertions compare frame IDs/positions/orientations to the legacy metadata.
- Reconstruction: open triangular side frames, shaped wheels with tread subsets, separate axles/bearings, reference-visible fasteners, planar GS-derived color maps and PBR. Width 0.914 m, frame 0.587 m, top 0.266 m. Overall 0.7691 m conflicts with requested 0.737 m; wheel/axle geometry was not distorted. Rail web/foot dimensions and incomplete tread geometry remain visual estimates.
- Evidence: 17 reference/baseline views, multiple rendered refinement iterations and final integrated PNGs inspected directly. The initial corrected baseline mean IoU was 0.7368, not the historical unrepeatable 0.88. Final numerical results are regenerated in reports/cart_metrics.md. The 0.95 target and photorealistic equivalence are not achieved.
- Scene workload: live and dataset benchmark manifests retain one traversal, float64 timestamps, speed 0.5 m/s, seed 42, no defects, stage hash, frame times, GPU memory samples and missing-channel declarations. See reports/scene_performance.md. These do not measure the full seven-instrument pipeline. LiDAR background probe results/logs are separate.
- Runtime: local E:/App/isaacsim, RTX 5080. ISAAC_SIM_DIR was absent in the shell. Restricted execution prevented renderer-cache writes and returned empty images; running with installation/user cache access produced valid images. Installed stage, replicator, material and experimental RTX APIs were inspected before use.
- Modified implementation/configuration and exact commands are listed in reports/cart_reconstruction.md. Generated assets include assets/cart/rail_cart.usd, textures, appearance.json, assets/lab/projectroom_gs_cleaned.usdc plus source-hash sidecar, and rebuilt portal_scene.usd/.json. Original source and cart-only assets remain intact.

Remaining: GS baked shadows/sparse residual fragments, cleaner-than-scan materials, unmeasured small mechanical dimensions, incompatible overall-length measurement, true occlusion-aware multi-view albedo/normal recovery, and full sensor capture/thermal/acoustic pipelines. Do not interpret a missing/failed LiDAR diagnostic as invisibility of GS. M0 scene composition and multi-view evidence exist; M1?M4 seven-stream acquisition/fusion and V0?V4 Viewer work are still pending. Next scene checkpoint: reconcile physical wheel/axle/overall-length measurements and obtain calibrated source photographs for appearance recovery; next sensing checkpoint: use the background diagnostic evidence to resolve near-field coverage before building acquisition.

Commands: see reports/cart_reconstruction.md. Reports and PNGs are local artifacts; static previews are not live streams. Sensor timestamps are benchmark/probe-specific, never a fabricated seven-stream pass.


LiDAR investigation outcome: reports/lidar_background.md documents three approaches. Writer-only update returned scans but did not prove GS streaming. Combined update produced stale timestamps/imagery. Orchestrator stepping rendered the GS but yielded zero GMO callbacks. The diagnostic now rejects empty/stale results. GS LiDAR interaction remains unverified, not invisible by assumption. MotionBVH warnings also remain for future moving scans. The final scene audit verifies explicit mesh-only cart Gprims, valid index topology, resolved texture assets, seven frame IDs and the original GS SHA256.

Compatibility follow-up: wheel profile parents were corrected to retain axle-center attachment transforms, and the final audit/benchmark asserts those origins. Legacy flange paths are attachment anchors with a portal_sim:geometry relationship to a profile face subset; no duplicate wheel geometry is introduced. Final reports are generated from the refreshed exact-stage manifests, not the intermediate runs.


Final exact-stage verification: scene SHA256 `e6194ebea3936bb529dbf9cbe9d53ae27d09e29cca37260a9e8fcbbfb7b174b9` matches the comparison, both benchmark manifests and scene_audit.json. Audit passed: 46 mesh Gprims, valid topology, resolved standalone/cart textures and seven sensor frames. Original GS SHA256 remains `224d1b42b6823ac68282914e66fbf6957a7c94d6c06be08d370e9ed88746b8fb`. Final mean IoU 0.7518 versus baseline 0.7368; union foreground MAE 41.95 versus 53.11 /255; final SSIM 0.3711. Live camera workload 5.54 FPS / RTF 0.183 / sampled board VRAM 7108 MiB; dataset 1.48 FPS / RTF 0.049 / 8318 MiB. Both recorded one monotonic 99-frame traversal, 0.033333?3.300000 s relative timestamps, no black camera frames. These are scene-only measurements, not achieved seven-stream acquisition rates. Reports contain all per-view scores and workload caveats. The LiDAR diagnostic failed its empty/stale-data validation and remains inconclusive.
