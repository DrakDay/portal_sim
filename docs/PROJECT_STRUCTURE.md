# Rail Cart Inspection Portal | Repository structure and implementation plan

2026-12-12 · Active layout and implementation plan. M0, M1 (dual LiDAR) and the refactoring P0–P5 (merged into `main` 2026-12-12; the P0 local-only safety net was deleted afterwards, see §5), including P1 (typed config layer, manifest-first reprocessing, output-root isolation — offline-verified, Isaac runtime verification pending in P2), and P5 (engineering standards) are in place; **V1 live viewer** (gateway + viewer, live first by user decision 2026-12-12) is implemented on branch `feat/v1-live-viewer`; later stages (V2–V4, M2–M5) remain planned. Detailed status lives in [FUSION_STATE.md](FUSION_STATE.md); requirements in [PROJECT_SPEC.md](PROJECT_SPEC.md); design and acceptance in [SENSOR_FUSION.md](SENSOR_FUSION.md); engineering standards and roles in [ENGINEERING_STANDARDS.md](ENGINEERING_STANDARDS.md). This file answers one question: **where does each piece of the M0–M5 / V0–V4 work live, and which code may depend on which.**

## 1. Layers and dependency rules

```mermaid
flowchart LR
    CFG[config/*.yaml] --> SIM & SYN & CORE & FUS & EVAL & GW
    SIM[sim/ · Isaac Sim] -->|writes runs/| RUNS[(runs/pass_XXXX)]
    SYN[synth/ · thermal, acoustic] -->|reads generation data, writes runs/| RUNS
    RUNS --> CORE[portal_core/ · contracts, readers, time, calibration]
    CORE --> FUS[fusion/ · algorithms]
    CORE --> EVAL[evaluation/]
    FUS --> EVAL
    CORE & FUS --> GW[gateway/ · local HTTP]
    SIM -. live channel: scans, presentation frames, status; control channel: commands, acks .-> GW
    GW --> WEB[viewer/ · browser]
```

| Rule | Enforcement |
|---|---|
| Only `sim/` and `tools/` import `isaacsim`, `omni` or start a `SimulationApp`. `pxr` alone is allowed in `sim/`, `tools/` and asset utilities. | `tests/test_boundaries.py` scans imports per directory |
| `fusion/` and `gateway/` read observations only through `portal_core` readers with the manifest allowlist. They never open `labels.json`, `truth/`, semantic IDs or injected clock/defect parameters. | Reader API has no truth accessor; boundary test greps for `truth/` and `labels.json` outside `sim/`, `synth/`, `evaluation/` |
| `evaluation/` is the only consumer of truth. It compares fusion outputs against truth after the fact. | Same test |
| `viewer/` talks only to `gateway/` over localhost HTTP. It never reaches the Isaac Sim python_server (127.0.0.1:8226). The gateway talks to the simulator only through the live channel (`runtime.live.port`) and the control channel (`runtime.live.control_port`). | Gateway binds `runtime.gateway` (loopback, schema-checked); `portal_core.live.check_loopback` rejects non-loopback hosts and port 8226 for every server and client; config rejects 8226 and colliding ports; `tests/test_boundaries.py GatewayBoundaryTests` (no truth paths, no 8226, no Isaac imports, no external viewer resources) |
| Parameters come from `config/` through the single typed loader (`portal_core/config.py` + `portal_core/config_schema.py`). Code holds no geometry, rates or thresholds. | Fail-fast schema validation + `tests/test_config_layer.py`; config hashes recorded in every manifest |
| Replay works without Isaac Sim installed: `portal_core`, `fusion`, `evaluation`, `gateway`, `viewer` must run on recorded `runs/`. | Tracked tests build synthetic runs with `RunWriter` and replay them through `tools/run_fusion.py`, `evaluation/m1_lidar.py` and `tools/pointcloud_view.py` (`tests/test_config_layer.py`, `tests/test_fusion_components.py`); no tracked recorded-run fixture exists since the P0 safety net was removed (see §5) |

## 2. Target layout

| Path | Role | Current (2026-12-12) | Introduced in |
|---|---|---|---|
| `config/` | All runtime parameters, one file per concern, loaded via `portal_core/config.py` (with optional `config/env/<name>.yaml` overlays via `PORTAL_SIM_ENV`) | `portal.yaml`, `sensors.yaml`, `cart_model.yaml`, `lab_room.yaml`, `presentation.yaml`, `cart_validation.yaml`, `capture.yaml`, `fusion.yaml`, `runtime.yaml`, `scene_calibration.json` | exists |
| `config/runtime.yaml` | Explicit project runtime overrides; runtime defaults (seed, GPU device, live channel settings, and runs/output/lab-assets/source-scan roots) live in `RuntimeConfig`/`LiveConfig` and are env-overridable via `PORTAL_SIM_ENV` and `PORTAL_SIM_*` | exists (explicit overrides only; defaults in schema) | P1 |
| `config/scene_calibration.json` | Tracked expected sensor-frame calibration baseline (`frame_id`, `origin`, `rpy_deg` for all 9 instruments; user-approved 2026-12-12); validated by `portal_core/config.py` at scene build | exists | P1 |
| `config/temperatures.yaml` | Component temperature table for thermal synthesis | **missing** (referenced by PROJECT_SPEC) | M3 |
| `config/capture.yaml` | Pass plan: speed, travel range, warm-up/tail, timeline update rate, LiDAR capture options (seed and runtime root defaults live in `RuntimeConfig` in `portal_core/config_schema.py`, with `config/runtime.yaml` as an empty override mapping plus `PORTAL_SIM_ENV` / `PORTAL_SIM_*` overrides; no scene benchmark/workload-profile config currently exists — M5/V4 will define it) | exists | M1 |
| `config/viewer.yaml` | Live/replay viewer: status rate, RTF and rate windows, stale threshold, control acknowledgement timeout, browser point budget and queues, speed choices, gateway fusion options (ports live in `runtime.live` / `runtime.gateway`) | exists | V1 |
| `config/fusion.yaml` | Online fusion parameters; later per-defect rules, association tolerances, score definitions | exists (M1 dual-LiDAR online fusion) | M1 (online), M4 (defect rules) |
| `assets/` | Scene and asset files. `assets/cart/` is the **frozen cart** (rail_cart.usd + textures + appearance.json); `assets/source/` original scan (ignored, never modified); `assets/lab/*.usdc` derived splats (ignored, regenerated) | as described | exists |
| `sim/` | Isaac Sim side: scene build, presentation camera, single-pass capture, live preview server, plus Isaac-free asset-signature and RTX-attribute helpers | `sim/scene.py`, `gs_edit.py`, `cart_refinement.py`, `presentation.py`, `scene_preview.py`, `room_proxy.py`, `lidar_raycast.py`, `capture.py`, `asset_signatures.py` (USD-free cache signatures for derived lab assets), `lidar_settings.py` (portable min-range to RTX attributes) | moved at M1 start; helpers added in P1 |
| `sim/live.py`, `sim/live_session.py` | Live simulation for the viewer: stage loaded once, passes as acquisition epochs on one continuous timeline, presentation frames (JPEG) on the live channel, control commands with acknowledgements; each pass writes `runs/<pass_id>/` | exists | V1 |
| `sim/capture.py` | One traversal → `runs/pass_XXXX/` (RGB, both LiDARs, thermal label frames, source transforms, presentation frames, generation-only data) | exists (M1 LiDAR + `--live`) | M1 (LiDAR), M2 (RGB + presentation), M3 (thermal masks, sources) |
| `synth/thermal.py`, `synth/acoustic.py` | Offline synthesis from recorded masks / source trajectories; no Isaac | — | M3 |
| `portal_core/` | Python package: single typed config loader and schema, resource-root isolation, run layout and manifest schema, stream readers with allowlist, float64 time base, calibration and frames, component naming, live channel | `config.py` + `config_schema.py` (single typed loader, `ResourceRoots`, calibration baseline checks), `run_io.py` (readers), `writer.py` (only truth writer), `lidar.py` (manifest-first device profile), `live.py` (localhost publisher / subscriber; meta per epoch, scan, frame, status with per-kind bounded queues), `live_control.py` (control state machine, command contract, loopback control channel, pacer), `live_metrics.py` (measured real-time factor, rates, gap counting) | M1; config layer added in P1; live viewer additions in V1 |
| `fusion/` | Dual-LiDAR merge, motion estimation, association, modality evidence, decision, Alert JSON | `lidar_merge.py`, `background.py`, `online.py` (per-scan fusion), `rgb_colour.py` (data-level RGB-to-LiDAR colouring, 2026-12-14; vectorised projection helper `portal_core.camera.project_points`) | M1 (merge, online), M2 (projection), M4 (decision) |
| `evaluation/` | Metrics against truth: P/R/F1, localisation error, timing residuals, coverage | `m1_lidar.py` (writes derived reports to `<output_root>/<pass>/evaluation_m1/`; default compatible layout sets `runs_root` and `output_root` to repo `runs/`, while overriding `PORTAL_SIM_RUNS_ROOT` / `PORTAL_SIM_OUTPUT_ROOT` isolates derived outputs from shared recordings, which are read-only by convention) | M1, M4, M5 |
| `gateway/` | Local HTTP + event stream: run discovery, time-indexed samples, A/B jobs, controls | `python -m gateway --live` / `--replay <pass>`: `state.py` (routing, device health, missing data), `sources.py` (live link with reconnect, replay source), `fusion_worker.py` (online fusion, unbounded scan queue), `hub.py` (per-browser bounded queues), `server.py` (stdlib HTTP + SSE), `app.py`; run discovery, time-indexed samples and A/B jobs pending | V1 (live), V2 (replay, A/B) |
| `viewer/` | Browser front end, eight workspaces | `index.html`, `app.js`, `acquisition.js` (acquisition identity, image sync; also tested under Node), `pointcloud.js` (canvas point cloud, no external libraries), `style.css`: Overview and Sensors (live and replay) | V1 (Overview, Sensors live), V2 (replay seek/step, Fusion Lab), V3, V4 |
| `tools/` | Offline diagnostics and validation: cart comparison, scene audit, GUI viewer, fusion runner, point-cloud viewer, render-latency check, thermal fault batch | `tools/validate_cart.py`, `audit_scene.py`, `open_scene.py`, `run_fusion.py`, `pointcloud_view.py`, `check_render_latency.py`, `thermal_batch.py` (the former `check_lidar_background.py` was removed in P2) | moved at M1 start |
| `experiments/` | Versioned experiment plans (seed/speed/defect sweeps) as YAML; derived results go to the validated output root (recorded `runs/` are read-only; see [ENGINEERING_STANDARDS.md §3](ENGINEERING_STANDARDS.md#3-configuration-management)) | — | M5 / V4 |
| `tests/` | unittest for everything that does not need Isaac; boundary test; config contract tests; synthetic fixtures | `test_m1_lidar.py`, `test_config_layer.py` (P1 typed loader, output-root isolation, non-Isaac integration), `test_boundaries.py` (layers, truth isolation, `/World` literals, side-effect-free imports), `test_scene_layer.py`, `test_fusion_components.py`, `test_evaluation_config.py`, `test_capture_layer.py` (P3/A9 capture layer), `test_live_viewer.py` (V1: protocol, control state machine, measured RTF, gateway routing, missing data, browser reconnect, replay), `test_fusion_view.py`, `test_m2_rgb.py` (M2: RGB profiles/resolution config, lens model, delivery accounting, off-loop PNG/JPEG); all tracked (267 tests after the sim-speed change, 2026-12-14). Run with `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` (see [ENGINEERING_STANDARDS.md §6](ENGINEERING_STANDARDS.md#6-testing-and-verification); Isaac's python has no pytest) | M1; config tests added in P1 |
| `docs/` | Five documents under `docs/` (see AGENTS.md routing) | exists (`PROJECT_SPEC`, `SENSOR_FUSION`, `FUSION_STATE`, `PROJECT_STRUCTURE`, `ENGINEERING_STANDARDS`) | — |
| `runs/` | Recorded passes (`runs/pass_XXXX/` per PROJECT_SPEC "数据格式" + SENSOR_FUSION §9 additions). Default compatible layout sets both `runs_root` and `output_root` to repo `runs/`; when `runs_root` points to shared recordings (read-only by convention), override `runtime.output_root` (e.g., via `PORTAL_SIM_*` or `config/env/`) to isolate derived outputs (evaluation reports, fusion replay results, background caches, point-cloud views, experiments) under a separate validated output root | ignored | M1; configurable output-root isolation in P1 |
| `preview/`, `reports/`, `wip/` | Static previews, run logs and reports, scratch work | ignored | exists |

The `scripts/` → `sim/` + `tools/` move was the first change of M1 (2026-12-11), with path updates in configs and docs. Entry points kept their names; historical session-log entries keep the old paths.

## 3. Frozen cart

The production scene references `assets/cart/rail_cart.usd` (`portal.yaml` `cart.asset`). `scene.py` does not regenerate it. To change the cart: edit `config/cart_model.yaml` or `cart_refinement.py`, run `scene.py --rebuild-cart`, check `tools/validate_cart.py` output, then commit the regenerated `assets/cart/`. The asset stores the hashes of both inputs (`portal_sim:cart_sources`); a normal build warns when they drift. Structural defects (PROJECT_SPEC "缺陷注入") are authored as per-run USD overrides on the referenced cart, never by editing the frozen asset.

## 4. Implementation order

M (sensing) and V (viewer) stages interleave so each viewer stage has real recorded data. One branch per stage (`m1-dual-lidar`, `v1-replay`, …); handoff entry in FUSION_STATE at the end of each.

| # | Stage | Builds | Depends on | Exit evidence (detail in SENSOR_FUSION §6, §10) |
|---|---|---|---|---|
| 1 | **M0** Scene audit | done in scene/tools; frozen cart; depth-mask validation | — | Recorded in FUSION_STATE 2026-12-11. Open: GS-vs-mesh LiDAR duplicate returns, semantic labels of camera-hidden proxies |
| 2 | **M1** Dual LiDAR — **done 2026-12-11** | repo move; `config/capture.yaml`, `config/fusion.yaml`; `sim/capture.py` (+ `--live`), `sim/room_proxy.py`, `sim/lidar_raycast.py`; `portal_core` (run I/O, writer, LiDAR profile, live channel); `fusion/` (merge, background, online); `evaluation/m1_lidar.py`; `tools/run_fusion.py`, `tools/pointcloud_view.py`; `tests/` | M0 | Empty and moving passes, per-ring hits, near-field coverage, monotonic float64 times, GS/proxy return classification; real-time online fusion (option A). Report: FUSION_STATE 2026-12-11 M1 entry |
| 3 | **V0 / V1** Inventory, **live** Overview + Sensors — **done 2026-12-12** (live first, user decision 2026-12-12) | `sim/live.py` + `sim/live_session.py`; `gateway/`; `viewer/` Overview + Sensors; live presentation frames; browser control | M1 | Browser-driven Isaac pass with acknowledged controls, measured RTF, fps, latency, drops, VRAM, reconnect without lost scans (FUSION_STATE 2026-12-12 V1 entry) |
| 3b | **V2a** Replay | `gateway/` run discovery, samples, cursor; seek/step; presentation frames recorded by capture | V1, M2 | Replay of one pass without Isaac; seek/pause/step; explicit gaps |
| 4 | **M2** Single Pass alignment | RGB + presentation in the same capture; `fusion/rgb_colour.py` (RGB colouring of the fused cloud, 2026-12-14); shared structural defect via cart override | M1 | One run ID, RGB on LiDAR geometry, timing residuals, defect visible in RGB + LiDAR + semantics |
| 5 | **V2** Fusion Lab | A/B jobs, saved `experiments/<id>/selection.json`, layer vs input semantics | M1–M2 runs | Left/right/dual comparison reproducible after reload |
| 6 | **M3** Thermal + acoustic | `config/temperatures.yaml`; `synth/thermal.py`, `synth/acoustic.py`; generation-only data from capture | M2 | Healthy + single-fault runs per side, validated independently |
| 7 | **M4** Nine-stream fusion | `fusion/association`, `fusion/decision`, Alert JSON; `evaluation/` | M3 | Correct axle/side, missing/conflicting streams, truth isolation test |
| 8 | **V3** Multi-modal analysis | Viewer workspaces 3D Reconstruction, Tracking, Calibration, Defect Analysis | M4 | Linked evidence drill-down, unavailable states |
| 9 | **M5 / V4** Robustness, experiments | `experiments/` sweeps; live control under full sensor load (basic live control is V1); benchmark of both profiles (no benchmark script or workload-profile config currently exists; M5/V4 will define them) | M4, V3 | Seeded sweeps, live/replay badges, measured rates, VRAM, p95 latency |

## 5. Version control

| Tracked | Ignored (`.gitignore`) |
|---|---|
| `config/` (incl. `runtime.yaml`, `scene_calibration.json`, `hit_classes.yaml`), code directories, `docs/`, `AGENTS.md`, `CLAUDE.md`, `assets/portal_scene.usd/.json`, `assets/cart/`, `assets/lab/*.json` sidecars, all of `tests/` | `assets/source/`, `assets/lab/*.usdc`, `runs/`, `preview/`, `reports/`, `wip/`, `assets/wip/` |

**P0 safety net removed (2026-12-12):** after the refactoring P0–P5 was merged into `main`, the local-only P0 safety net (`tests/fixtures/` with the `m1_small` replay fixture and golden `expected.json`, `tests/baselines/` with `metrics_pre_refactor.json` and `scene_snapshot.json`, `tests/test_m1_regression.py`, `tests/test_pure_functions.py`, `tools/scene_snapshot.py`) and its `.git/info/exclude` entries were deleted, as the user decided on 2026-12-12. That settles the earlier conflict with the audit's tracked-fixture target in favour of deletion: no recorded-run golden or scene snapshot exists any more. Regression protection is the tracked unit suite only (see `tests/` above); Isaac-side behaviour is checked by explicit, user-approved capture and scene runs whose evidence is recorded in FUSION_STATE.

Evidence that a handoff relies on is summarised in FUSION_STATE with paths and numbers, because `reports/` and `preview/` exist only on the machine that produced them.
