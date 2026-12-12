# Rail Cart Inspection Portal | Repository structure and implementation plan

2026-12-12 · Active layout and implementation plan. M0 and M1 (dual LiDAR) are implemented and refactoring P0 (local-only safety net) is in place; later stages (V0–V4, M2–M5) remain planned. Detailed status lives in [FUSION_STATE.md](FUSION_STATE.md); requirements in [PROJECT_SPEC.md](PROJECT_SPEC.md); design and acceptance in [SENSOR_FUSION.md](SENSOR_FUSION.md); engineering standards and roles in [ENGINEERING_STANDARDS.md](ENGINEERING_STANDARDS.md). This file answers one question: **where does each piece of the M0–M5 / V0–V4 work live, and which code may depend on which.**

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
    SIM -. live previews, controls .-> GW
    GW --> WEB[viewer/ · browser]
```

| Rule | Enforcement |
|---|---|
| Only `sim/` and `tools/` import `isaacsim`, `omni` or start a `SimulationApp`. `pxr` alone is allowed in `sim/`, `tools/` and asset utilities. | `tests/test_boundaries.py` scans imports per directory |
| `fusion/` and `gateway/` read observations only through `portal_core` readers with the manifest allowlist. They never open `labels.json`, `truth/`, semantic IDs or injected clock/defect parameters. | Reader API has no truth accessor; boundary test greps for `truth/` and `labels.json` outside `sim/`, `synth/`, `evaluation/` |
| `evaluation/` is the only consumer of truth. It compares fusion outputs against truth after the fact. | Same test |
| `viewer/` talks only to `gateway/` over localhost HTTP. It never reaches the Isaac Sim python_server (127.0.0.1:8226). | Gateway binds 127.0.0.1; no proxy route to 8226 |
| Parameters come from `config/`. Code holds no geometry, rates or thresholds. | Review; config hashes recorded in every manifest |
| Replay works without Isaac Sim installed: `portal_core`, `fusion`, `evaluation`, `gateway`, `viewer` must run on recorded `runs/`. | CI-style test on a small fixture run under `tests/fixtures/` (currently local-only under P0; see §5) |

## 2. Target layout

| Path | Role | Current (2026-12-12) | Introduced in |
|---|---|---|---|
| `config/` | All runtime parameters, one file per concern | portal, sensors, cart_model, lab_room, presentation, rendering, cart_validation, capture, fusion | exists |
| `config/temperatures.yaml` | Component temperature table for thermal synthesis | **missing** (referenced by PROJECT_SPEC) | M3 |
| `config/capture.yaml` | Pass plan: speed, seed, travel range, warm-up, active profile (`rendering.yaml` profiles move here or are referenced) | exists | M1 |
| `config/fusion.yaml` | Online fusion parameters; later per-defect rules, association tolerances, score definitions | exists (M1 dual-LiDAR online fusion) | M1 (online), M4 (defect rules) |
| `assets/` | Scene and asset files. `assets/cart/` is the **frozen cart** (rail_cart.usd + textures + appearance.json); `assets/source/` original scan (ignored, never modified); `assets/lab/*.usdc` derived splats (ignored, regenerated) | as described | exists |
| `sim/` | Isaac Sim side: scene build, presentation camera, single-pass capture, live preview server | `sim/scene.py`, `gs_edit.py`, `cart_refinement.py`, `presentation.py`, `scene_preview.py`, `room_proxy.py`, `lidar_raycast.py`, `capture.py` | moved at M1 start |
| `sim/capture.py` | One traversal → `runs/pass_XXXX/` (RGB, both LiDARs, thermal label frames, source transforms, presentation frames, generation-only data) | exists (M1 LiDAR + `--live`) | M1 (LiDAR), M2 (RGB + presentation), M3 (thermal masks, sources) |
| `synth/thermal.py`, `synth/acoustic.py` | Offline synthesis from recorded masks / source trajectories; no Isaac | — | M3 |
| `portal_core/` | Python package: run layout and manifest schema, stream readers with allowlist, float64 time base, calibration and frames, component naming, live channel | `run_io.py` (readers), `writer.py` (only truth writer), `lidar.py` (device profile), `live.py` (localhost publisher / subscriber) | M1, grows each stage |
| `fusion/` | Dual-LiDAR merge, motion estimation, association, modality evidence, decision, Alert JSON | `lidar_merge.py`, `background.py`, `online.py` (per-scan fusion) | M1 (merge, online), M2 (projection), M4 (decision) |
| `evaluation/` | Metrics against truth: P/R/F1, localisation error, timing residuals, coverage | `m1_lidar.py` (pre-P1 writes `runs/<pass>/evaluation_m1/`; migrating to dedicated output root in P1 — see [ENGINEERING_STANDARDS.md §3](ENGINEERING_STANDARDS.md#3-configuration-management)) | M1, M4, M5 |
| `gateway/` | Local HTTP + event stream: run discovery, time-indexed samples, A/B jobs, controls | — | V1 |
| `viewer/` | Browser front end, eight workspaces | — | V1 (Overview, Sensors), V2 (Fusion Lab), V3, V4 |
| `tools/` | Offline diagnostics and validation: cart comparison, scene audit, LiDAR background check, GUI viewer, fusion runner, point-cloud viewer | `tools/validate_cart.py`, `audit_scene.py`, `check_lidar_background.py`, `open_scene.py`, `run_fusion.py`, `pointcloud_view.py` (plus local-only `scene_snapshot.py` during P0 refactoring; see §5) | moved at M1 start |
| `experiments/` | Versioned experiment plans (seed/speed/defect sweeps) as YAML; derived results go to the validated output root (recorded `runs/` are read-only; see [ENGINEERING_STANDARDS.md §3](ENGINEERING_STANDARDS.md#3-configuration-management)) | — | M5 / V4 |
| `tests/` | unittest for everything that does not need Isaac; boundary test; synthetic fixtures | `test_m1_lidar.py` (tracked); local-only P0 safety net (`test_m1_regression.py`, `test_pure_functions.py`, `fixtures/`, `baselines/`; see §5). Run with `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` (see [ENGINEERING_STANDARDS.md §6](ENGINEERING_STANDARDS.md#6-testing-and-verification); Isaac's python has no pytest) | M1 |
| `docs/` | Five documents under `docs/` (see AGENTS.md routing) | exists (`PROJECT_SPEC`, `SENSOR_FUSION`, `FUSION_STATE`, `PROJECT_STRUCTURE`, `ENGINEERING_STANDARDS`) | — |
| `runs/` | Recorded passes (`runs/pass_XXXX/` per PROJECT_SPEC "数据格式" + SENSOR_FUSION §9 additions) | ignored | M1 |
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
| 3 | **V0 / V1** Inventory, Overview + Sensors replay | `gateway/` (run discovery, samples, cursor); `viewer/` Overview + Sensors; presentation frames recorded by capture | M1 run | Replay of one pass without Isaac; seek/pause/step; explicit gaps |
| 4 | **M2** Single Pass alignment | RGB + presentation in the same capture; `fusion/projection`; shared structural defect via cart override | M1 | One run ID, RGB on LiDAR geometry, timing residuals, defect visible in RGB + LiDAR + semantics |
| 5 | **V2** Fusion Lab | A/B jobs, saved `experiments/<id>/selection.json`, layer vs input semantics | M1–M2 runs | Left/right/dual comparison reproducible after reload |
| 6 | **M3** Thermal + acoustic | `config/temperatures.yaml`; `synth/thermal.py`, `synth/acoustic.py`; generation-only data from capture | M2 | Healthy + single-fault runs per side, validated independently |
| 7 | **M4** Seven-stream fusion | `fusion/association`, `fusion/decision`, Alert JSON; `evaluation/` | M3 | Correct axle/side, missing/conflicting streams, truth isolation test |
| 8 | **V3** Multi-modal analysis | Viewer workspaces 3D Reconstruction, Tracking, Calibration, Defect Analysis | M4 | Linked evidence drill-down, unavailable states |
| 9 | **M5 / V4** Robustness, live, experiments | `experiments/` sweeps; live control through gateway; benchmark of both profiles (no benchmark script exists after 2026-12-11) | M4, V3 | Seeded sweeps, live/replay badges, measured rates, VRAM, p95 latency |

## 5. Version control

| Tracked | Ignored (`.gitignore`) | Local-only during refactoring (`.git/info/exclude`) |
|---|---|---|
| `config/`, code directories, `docs/`, `AGENTS.md`, `CLAUDE.md`, `assets/portal_scene.usd/.json`, `assets/cart/`, `assets/lab/*.json` sidecars, tracked `tests/` (`tests/test_m1_lidar.py`) | `assets/source/`, `assets/lab/*.usdc`, `runs/`, `preview/`, `reports/`, `wip/`, `assets/wip/` | P0 safety net (user decision 2026-12-12): `tests/fixtures/`, `tests/baselines/`, `tests/test_m1_regression.py`, `tests/test_pure_functions.py`, `tools/scene_snapshot.py` |

**Current decision and unresolved conflict (2026-12-12):** Per the user's 2026-12-12 decision, the P0 refactoring safety net (`tests/fixtures/`, `tests/baselines/`, `tests/test_m1_regression.py`, `tests/test_pure_functions.py`, `tools/scene_snapshot.py`) stays **local-only**, excluded via `.git/info/exclude` (not `.gitignore`), is never pushed, and is scheduled to be deleted after refactoring completes. **Unresolved conflict:** this conflicts with the architecture audit / §1 target, which originally assumed a small tracked fixture under `tests/fixtures/` (and permanent regression tests) for continuous non-Isaac replay verification across machines. This document records the active 2026-12-12 user decision and flags the conflict without resolving it; a user decision is required after refactoring on whether to delete all P0 artifacts or promote a small tracked regression fixture/test suite.

Evidence that a handoff relies on is summarised in FUSION_STATE with paths and numbers, because `reports/` and `preview/` exist only on the machine that produced them.
