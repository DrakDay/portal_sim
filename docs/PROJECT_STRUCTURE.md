# Rail Cart Inspection Portal | Repository structure

2026-12-20 · Layout after the six-phase refactoring of 2026-12-20 (the 2026-12-17 restructure moved the
directories; this round split the catch-all modules inside them). This file answers one question: **where does each piece of code live, and which code may depend on which.** The other documents and what each answers: [AGENTS.md](../AGENTS.md).

## 1. Layers and dependency rules

```mermaid
flowchart LR
    CFG[config/*.yaml] --> SIM & SYN & CORE & FUS & EVAL & BE
    SIM[sim/ · Isaac Sim] -->|writes runs/| RUNS[(runs/pass_XXXX)]
    SYN[synth/ · thermal synthesis] --> SIM
    RUNS --> CORE[portal_core/ · contracts: config, runs, sensors, calibration, live, profiling]
    CORE --> FUS[fusion/ · inference]
    CORE --> DEC[decision/ · the decision seat]
    CORE --> ORC[orchestration/ · one inspection, pure]
    CORE --> EVAL[evaluation/ · the only reader of truth]
    FUS --> EVAL
    CORE & FUS & DEC & ORC --> BE[backend/ · local HTTP + SSE, hosts the orchestrator]
    SIM -. live channel: scans, frames, status; control channel: commands, acks .-> BE
    BE --> FE[frontend/ · browser]
```

Allowed imports between packages (everything else is a violation):

| Package | May import |
|---|---|
| `portal_core/` | nothing else of the project |
| `synth/` | `portal_core` |
| `sim/` | `portal_core`, `synth` |
| `fusion/` | `portal_core` |
| `decision/` | `portal_core` |
| `orchestration/` | `portal_core` |
| `evaluation/` | `portal_core`, `fusion` |
| `backend/` | `portal_core`, `fusion`, `decision`, `orchestration` |
| `tools/` | any package (entry scripts) |

| Rule | Enforcement |
|---|---|
| The table above, for every module and sub-package, imports inside functions included; no import cycles. | `tests/architecture/test_layer_dependencies.py` |
| Only `sim/` and `tools/` import `isaacsim`, `omni`, `pxr` or `carb`, or start a `SimulationApp`. Everything else, and the Isaac-free part of `sim/`, imports without them and without side effects. | `tests/architecture/test_layer_dependencies.py`, `tests/architecture/test_isaac_isolation.py` |
| `decision/` and `orchestration/` see perception only as the inspection view (`portal_core/inspection`) and never read truth, a recording or the simulator. Both are pure (no Isaac, no I/O), so every path of an inspection is a unit test. | `tests/architecture/test_truth_isolation.py`, `tests/architecture/test_isaac_isolation.py`, `tests/architecture/test_layer_dependencies.py` |
| `fusion/` and `backend/` read observations only through `portal_core` readers with the manifest allowlist. They never import the truth module, open `labels.json` or `truth/`, or read the generation temperatures. The simulator's command-line contract (`portal_core/simulator_cli.py`) is used by `sim/`, `backend/` and `tools/` only, so inference does not depend on how the simulator is started. | `tests/architecture/test_truth_isolation.py`, `tests/architecture/test_layer_dependencies.py` |
| `evaluation/` is the only consumer of truth; `tools/pointcloud_view.py` is the one allowlisted diagnostic exception. | `tests/architecture/test_truth_isolation.py` |
| `frontend/` talks only to `backend/` over localhost HTTP. It never reaches the Isaac Sim python_server (127.0.0.1:8226). The backend talks to the simulator only through the live channel (`runtime.live.port`) and the control channel (`runtime.live.control_port`). Neither computes a fusion quantity. | The backend binds `runtime.gateway` (loopback, schema-checked); `portal_core.live.check_loopback` rejects non-loopback hosts and port 8226; `tests/architecture/test_backend_frontend_roles.py` |
| Parameters come from `config/` through the single typed loader (`portal_core/config/`). Code holds no geometry, rates or thresholds; prim paths come from `config/scene/scene.yaml` through `sim/scene_builder/authoring/prim_paths.py`. | Fail-fast schema validation, `tests/unit/portal_core/config/`, `tests/architecture/test_config_access.py`, `tests/architecture/test_usd_path_convention.py`; config hashes recorded in every manifest |
| Replay works without Isaac Sim installed: `portal_core`, `fusion`, `evaluation`, `backend`, `frontend` run on recorded `runs/`. | Tests build synthetic runs with `RunWriter` and replay them (`tests/integration/test_recording_to_fusion.py`, `tests/unit/backend/sources/test_replay.py`); no tracked recorded-run fixture exists since the P0 safety net was removed (see §5) |
| Every Isaac-only module of `sim/` and `tools/` still imports when `isaacsim`, `omni`, `carb`, `pxr` and `warp` are stubbed, so a moved or misspelled project import fails in the suite instead of in front of the GPU; every entry point answers `--help` without starting Isaac; no local variable shadows an imported module. It proves our own imports resolve, not that the Isaac API is used correctly. | `tests/architecture/test_module_imports.py` |
| Every directory holding tests is a package (unittest skips one without `__init__.py` silently); tests live only in `test_*.py` under `architecture/`, `unit/`, `integration/`, `regression/`; test modules share code only through `tests/fixtures/`; `tests/unit/` has a directory only for a source directory that exists. | `tests/architecture/test_test_layout.py` |
| Inside `frontend/`, no page calls into another page, no `render/` or `logic/` module reaches into a page, and `logic/` depends only on `logic/`. No file grows back into a catch-all. The viewer loads no external resource: it is served on loopback and must work with no network. | `tests/unit/frontend/test_page_wiring.py` (`ModuleBoundaries`) |
| One declaration of `--output-root`, and one builder of the override, for every entry point in any layer. | `tests/unit/portal_core/config/test_cli.py` |
| The portal geometry handed to `fusion/` is built by `portal_core/config/views.py`, never assembled at a call site. The list of call sites is derived from the sources, not written down. | `tests/unit/portal_core/config/test_views.py` |
| A device's video encoding settings never fall back to another device's, and a modality's stream list is discovered rather than hardcoded. | `tests/unit/portal_core/sensors/test_video_stream.py`, `tests/unit/portal_core/config/test_loader.py` |

Names that did not change with the directories, because recorded data and configuration use them: the class `Gateway` (`backend/app.py`), the configuration key `runtime.gateway`, the file `config/ui/viewer.yaml`, the profiler process name `gateway`, the log directory `wip/data/gateway_logs`. The static route `/viewer/` is still served as an alias of `/frontend/`, for browser bookmarks. The `python -m gateway` alias existed from the rename until 2026-12-17, when the user had it removed; the command is `python -m backend`.

## 2. Layout

```text
portal_sim/
├─ config/        every runtime parameter, grouped by what it describes (see below); runtime.yaml at the top, optional env/<name>.yaml overlays
├─ assets/        portal_scene.usd/.json, and one directory per environment/, subject/ and platform/ (see below)
├─ experiments/   versioned experiment plans (icp_comparison.yaml, timing_robustness.yaml)
├─ docs/          the documents of this project (see AGENTS.md for which one records what)
│
├─ sim/                              Isaac Sim side; the only code that starts a SimulationApp
│  ├─ scene.py  capture.py  live.py  command-line entry points (thin)
│  ├─ runtime.py                     SimulationApp bootstrap
│  ├─ scene_builder/                 builds assets/portal_scene.usd
│  │  ├─ build.py  context.py  export.py  checks.py  preview.py     the build: steps, inputs, export, checks, preview renders
│  │  ├─ visibility.py  presentation_camera.py                     camera/shadow visibility, audience camera
│  │  ├─ authoring/                  prim_paths.py (/World/... convention), usd_prims.py, geometry.py
│  │  ├─ environment/                gaussians.py (3DGS edits), room_unified.py (the one room mesh:
│  │  │                              LiDAR reflector + robot collider + clearance), signatures.py, stage.py
│  │  ├─ portal/                     placement.py (pure), instruments.py
│  │  ├─ robot/                      physics_stage.py: the project's only PhysX setup (scene, colliders, robot)
│  │  │                              mission_driver.py: steps physics, reads the pose, drives the gait
│  │  └─ cart/                       build.py; the refinement split (2026-12-20): geometry_refine.py (truss
│  │                                 arms, wheels, fasteners), materials.py (categories + the GS appearance
│  │                                 bake), splat_baker.py (3DGS sampling), uv_atlas.py (pure numpy, no pxr);
│  │                                 refinement.py re-exports them; frozen_asset.py (drift signature)
│  ├─ acquisition/                   one Single Pass
│  │  ├─ plan.py  session.py  rgb.py  thermal.py
│  │  └─ lidar/                      returns.py (pure), raycast.py (warp), rtx_attributes.py
│  └─ liveview/                      browser-controlled live simulation: session.py, frame_encoder.py
│
├─ synth/                            generation-side signal synthesis, no Isaac
│  └─ thermal.py  thermal_parts.py  thermal_fault_batch.py
│
├─ portal_core/                      contracts shared by every layer; no Isaac, no truth on the observation side
│  ├─ config/                        loader.py (discovers config/ by folder; no hardcoded section map since
│  │                                 2026-12-20), model.py, conversion.py, validation.py, views.py, video.py,
│  │                                 cli.py (the one --output-root flag), resources.py, errors.py
│  │  └─ schema/                     one module per config/*.yaml, plus field_types.py
│  ├─ runs/                          reader.py (allowlisted), writer.py (the only truth writer), truth.py,
│  │                                 replay.py (merging and pacing a pass's streams; Run.iter_scans is this)
│  ├─ sensors/                       lidar.py, rgb.py, thermal.py, image_stream.py, instruments.py
│  │                                 video_stream.py (recording), media_foundation.py (its encoder on Windows)
│  ├─ calibration/                   pinhole.py, presentation.py, scene_baseline.py
│  ├─ live/                          channel.py, control.py, metrics.py
│  ├─ profiling/                     recorder.py, analysis.py, live_stats.py
│  ├─ robot/                         mission.py: mission plan, waypoint selection and arrival state machine;
│  │                                 command.py: phase + observed pose -> base-frame velocity; trigger.py:
│  │                                 runs/<pass>/robot/mission.json (an observation, never truth). All pure.
│  ├─ inspection/                    contracts.py: the inspection view, the policy decision and the report
│  │                                 (JSON shapes and their checks; the decision seat's whole interface)
│  └─ simulator_cli.py               command-line contract of sim/capture.py and sim/live.py
│
├─ fusion/                           inference from observations
│  ├─ online.py                      one call per LiDAR scan; runs the stages in order
│  ├─ lidar/                         stages 1-7: preprocessing.py, background.py, motion.py, accumulation.py, merge.py
│  ├─ rgb/                           stage 8: frames.py, colouring.py
│  ├─ thermal/                       stage 9: frames.py, mapping.py, hotspots.py
│  ├─ compute/                       dispatch.py (numpy | gpu), numpy_kernels.py, warp_kernels.py
│  ├─ replay.py                      online fusion over a recorded pass, in this process (replaces the
│  │                                 subprocess evaluation/thermal_accuracy.py used to spawn)
│  └─ projection.py  voxel_grid.py  decision.py
│
├─ decision/                         the decision seat (AMIP §8): policy.py -- Policy, and today's occupants
│                                    RulePolicy (on_alert), OperatorPolicy (manual), OffPolicy (off); agent.py --
│                                    AgentPolicy (agent), a language model in the seat with the rule as fallback
│                                    (asked through backend/claude_cli.py). Reads the inspection view only.
│
├─ orchestration/                    one inspection from the gantry window to the report (AMIP §7-§10):
│                                    inspection.py (state machine, budget and request checks, report),
│                                    view.py (findings and gaps from perception's alert). Pure, no I/O.
│
├─ evaluation/                       metrics against truth: m1_lidar, colour_accuracy, thermal_accuracy, alert_accuracy,
│  │                                 render_latency, motion_robustness, timing_robustness (a recorded pass
│  │                                 replayed with clock errors, jitter, loss and late delivery)
│  ├─ surface_match.py               matching fused voxels to the reference surface, shared by colour and thermal
│  └─ icp/                           the offline ICP benchmark (2026-12-20, was one 1340-line file): se3.py,
│                                    frames.py, runners.py, metrics.py, plots.py, report.py; icp_benchmark.py
│                                    stays as its command-line entry point and re-exports the old names
│
├─ backend/                          web backend (python -m backend): loopback HTTP + SSE; no Isaac, no truth
│  ├─ __main__.py                    start-up wiring only
│  ├─ app.py  state.py  client_config.py  fusion_worker.py  sim_launcher.py  profile_history.py
│  ├─ inspection_host.py             hosts orchestration/: simulator lifecycle and fusion results in, the
│  │                                 seat asked, the robot sent, runs/inspections/<id>/ written
│  ├─ api/                           server.py (routes, static files, SSE), hub.py (per-browser queues)
│  └─ sources/                       live.py (link to the simulator), replay.py (a recorded pass in the live format)
│
├─ frontend/                         static web frontend, classic scripts in one global scope (no bundler)
│  ├─ index.html  style.css  app.js
│  ├─ logic/                         pure modules, also loaded by Node in tests: layers, projection,
│  │                                 display_config, thermal, fusion_logic, acquisition, perf_logic
│  ├─ shell/                         state.js, controls.js, navigation.js, sim_launch.js
│  ├─ render/                        primitives.js, gl_cloud.js, pointcloud_view.js, stage3d.js,
│  │                                 stage_overlays.js, stage_input.js, stack_chart.js
│  └─ pages/                         fusion_page.js, sensors_page.js, sensor_renderers.js, robot_page.js,
│                                    perf_page.js, perf_tables.js
│
├─ tools/                            operator and diagnostic scripts (run_fusion, pointcloud_view, bench_fusion, profile_report,
│                                    thermal_batch, check_render_latency, export_colour_reference; Isaac-side: audit_scene,
│                                    open_scene, validate_cart, export_layout)
│                                    waypoint_picker.html: pick the dock and inspection points on the measured floor
│                                    plan, served beside export_layout.py's JSON (see FUSION_STATE "常用命令")
│
└─ tests/                            python -m unittest discover -s tests
   ├─ architecture/                  the rules of §1 and the layout of the tests themselves
   ├─ unit/                          mirrors the source tree: tests/unit/portal_core/live/test_control.py tests portal_core/live/control.py
   ├─ integration/                   several packages or processes together
   ├─ regression/                    equivalence with frozen reference implementations
   └─ fixtures/                      synthetic data builders and fakes; the only test code other tests import
```

### What lives where, in `config/` and `assets/`

Both are grouped by what a thing IS, and the two groupings line up, so a new site or a new robot adds a
file to one and a directory to the other (2026-12-18):

| | `config/` | `assets/` |
|---|---|---|
| the world being simulated | `scene/` portal, scene, lab_room, scene_calibration.json | `environments/<name>/` |
| what is inspected | `subjects/` cart_model, cart_validation | `subjects/<name>/` |
| what observes it | `sensors/` sensors, temperatures, capture | — |
| what carries sensors around | `platforms/` robot | `platforms/<name>/` |
| how observations are processed | `fusion/` fusion, hit_classes, evaluation | — |
| what a person sees | `ui/` viewer, presentation | — |
| how an inspection is run | `inspection/` inspection (budget, waits, output) | — |

`config/runtime.yaml` stays at the top level: it is the only one about how THIS machine runs (paths,
seed, GPU, profiling), not about the system being simulated.

Folders are **discovered**, not listed (2026-12-20). `portal_core/config/loader.py` `discover()` walks
`config/`, and the file's stem is still the section name. A file whose stem does not name a section is a
**part** of the sibling section named after its folder, when that section declares a field of that stem:
`config/sensors/rgb.yaml` becomes `sensors.rgb` because `SensorsConfig` has an `rgb` field. So a sensor
type gets a file of its own by being added to the schema, and nothing has to learn about the folder. The
hardcoded map this replaced listed fourteen section names and could not express a per-device file at all.
`env/` is excluded: its files are overlays selected by `PORTAL_SIM_ENV`, not sections. A section name that
appears in two folders is an error, and a part may not duplicate a key of its parent
(`tests/unit/portal_core/config/test_loader.py`). Every part is hashed into the manifest, not just the
parent file.

Inside an environment the subdirectories say how each file came to be, which is also how git treats it:
`scan/` is captured once (Git LFS, never written to), `collision/` is modelled by hand (Git LFS),
`derived/` is computed (ignored, rebuilt from the tracked sidecars beside it).

Ignored by git: `runs/` (recorded passes), `preview/`, `reports/`, `wip/` and `assets/wip/` (scratch work and
intermediate files), and `assets/environments/projectroom_gs_*.usdc` (the derived splats; see below).

**Git LFS** (`.gitattributes`) holds the large binaries nothing here can regenerate: the original scan
`assets/environments/projectroom/scan/gs.usdc` (239 MB) and the collision proxies modelled from it.
The Blender project those meshes were built in is NOT tracked: nothing reads it at build time and it is
the modeller's working file, not an input (the user's decision, 2026-12-18). A clone needs `git lfs install` once; without them the scene cannot be built at all.
The three splats derived from the scan (474 MB) are deliberately NOT stored: the user chose source and
collision mesh only (2026-12-18), and `sim/scene_builder/environment/gaussians.py` `ensure_derived()`
rebuilds them on the first scene build from the selection parameters and source sha256 in each
`assets/environments/projectroom/derived/*.json` sidecar, which are tracked -- so the rebuild is verifiable rather than taken on trust.

### Where new code goes

| Adding | Goes to | Also needed |
|---|---|---|
| A configuration parameter | `config/<file>.yaml` with a source comment, the field in `portal_core/config/schema/<file>.py` | a consumer in production code (`tests/architecture/test_config_access.py` fails otherwise) |
| A fusion stage or algorithm | `fusion/<modality>/`, called from `fusion/online.py` | a unit test under `tests/unit/fusion/<modality>/`; nothing from `sim/`, no truth |
| A new sensor modality | contract in `portal_core/sensors/`, simulated acquisition in `sim/acquisition/`, synthesis in `synth/`, inference in `fusion/<modality>/` | manifest fields documented in SENSOR_FUSION |
| A real sensor recorder | a new top-level package that writes `runs/<pass_id>/` with `portal_core.runs.RunWriter` or publishes on `portal_core.live` | no change in `fusion/`, `evaluation/`, `backend/` (see DEVELOPER_GUIDE "Connecting real sensors") |
| A metric against truth | `evaluation/` | the truth files it reads listed in `portal_core/runs/truth.py`; surface matching comes from `evaluation/surface_match.py`, a replay of a pass from `fusion.replay.replay_pass` (never a subprocess), `--output-root` from `portal_core.config.cli` |
| A decision policy (a rule, an agent) | `decision/`, implementing `Policy.decide(view) -> decision or None` | reads only the view (`portal_core/inspection`); chosen in `decision.policy_for`; a unit test under `tests/unit/decision/` |
| A backend endpoint | route in `backend/api/server.py`, behaviour in `backend/app.py` | the payload documented in SENSOR_FUSION §9 |
| A page or panel of the viewer | `frontend/pages/`, drawing in `frontend/render/`, anything computable without the DOM in `frontend/logic/` | the script tag in `frontend/index.html`, in dependency order (`tests/unit/frontend/test_page_wiring.py`, which also forbids a page calling another page and a `render/` or `logic/` module reaching into a page) |
| A test | `tests/unit/<same path as the module>/test_<module>.py`; `tests/integration/` when it needs several packages | shared builders in `tests/fixtures/` |

## 3. Frozen cart

The production scene references `assets/subjects/rail_cart/rail_cart.usd` (`portal.yaml` `cart.asset`). `sim/scene.py` does not regenerate it. To change the cart: edit `config/subjects/cart_model.yaml` or one of the generator modules in `sim/scene_builder/cart/`, run `sim\scene.py --rebuild-cart`, check `tools/validate_cart.py` output, then commit the regenerated `assets/subjects/rail_cart/`. The asset stores the hashes of its inputs (`portal_sim:cart_sources`: `config/subjects/cart_model.yaml` and the generator files, under the names they had when the asset was frozen; `sim/scene_builder/cart/frozen_asset.py` maps those names to the current files); a normal build warns when they drift. The 2026-12-20 split added `geometry_refine.py`, `materials.py`, `splat_baker.py` and `uv_atlas.py` to that signature beside the `cart_refinement.py` key, because a file that can change the generated cart and is not in the signature would let the frozen asset go stale in silence; `tests/unit/sim/scene_builder/test_frozen_asset.py` checks that every module in that directory is listed. Structural defects (PROJECT_SPEC "缺陷注入") are authored as per-run USD overrides on the referenced cart, never by editing the frozen asset.

The cart was frozen again on 2026-12-17, after the restructure moved three of the four generator files and the sRGB transfer function moved to `portal_core/colour.py`: the signature matches the current sources, and all 28 textures are byte-identical to the asset before the restructure. The `.usd` itself is not byte-reproducible between builds, so `cart_asset_sha16` identifies a file while `portal_sim:cart_sources` identifies the content.

## 4. Implementation order

M (sensing) and V (viewer) stages interleave so each viewer stage has real recorded data. Status of each stage: FUSION_STATE.

| # | Stage | Builds | Depends on | Exit evidence (viewer stages: SENSOR_FUSION §10) |
|---|---|---|---|---|
| 1 | **M0** Scene audit | scene build and Isaac-side tools; frozen cart; depth-mask validation | — | Recorded in FUSION_STATE 2026-12-11. Open: GS-vs-mesh LiDAR duplicate returns, semantic labels of camera-hidden proxies |
| 2 | **M1** Dual LiDAR — **done 2026-12-11** | `config/sensors/capture.yaml`, `config/fusion/fusion.yaml`; `sim/capture.py` (+ `--live`), `sim/scene_builder/environment/lidar_proxy.py`, `sim/acquisition/lidar/raycast.py`; `portal_core` (runs, LiDAR profile, live channel); `fusion/lidar/`, `fusion/online.py`; `evaluation/m1_lidar.py`; `tools/run_fusion.py`, `tools/pointcloud_view.py` | M0 | Empty and moving passes, per-ring hits, near-field coverage, monotonic float64 times, GS/proxy return classification; real-time online fusion (option A) |
| 3 | **V0 / V1** Inventory, **live** Overview + Sensors — **done 2026-12-12** | `sim/live.py` + `sim/liveview/`; `backend/`; `frontend/`; live presentation frames; browser control | M1 | Browser-driven Isaac pass with acknowledged controls, measured RTF, fps, latency, drops, VRAM, reconnect without lost scans |
| 3b | **V2a** Replay — partial (seek, prefetch 2026-12-15) | `backend/sources/replay.py`: run discovery, seek, prefetch | V1, M2 | Replay of one pass without Isaac; seek/pause; explicit gaps. Single-frame step not done |
| 4 | **M2** Single Pass alignment — **done 2026-12-14** | RGB in the same capture (`sim/acquisition/rgb.py`); `fusion/rgb/` (RGB colouring of the fused cloud) | M1 | One run ID, RGB on LiDAR geometry, timing residuals |
| 5 | **V2** Fusion Lab | A/B jobs, saved `experiments/<id>/selection.json`, layer vs input semantics | M1–M2 runs | Left/right/dual comparison reproducible after reload |
| 6 | **M3** Thermal + acoustic — thermal **done 2026-12-14** (placeholder temperatures); acoustic **done 2026-12-21** (placeholder sound levels) | `config/sensors/{temperatures,sounds}.yaml`; `synth/{thermal*,acoustic}.py`, `sim/acquisition/{thermal,acoustic}.py`, `fusion/{thermal,acoustic}/` | M2 | Healthy + single-fault runs per side, validated independently |
| 7 | **M4** Nine-stream fusion — thermal decision slice 2026-12-15 | `fusion/decision.py`, Alert JSON; `evaluation/alert_accuracy.py` | M3 | Correct axle/side, missing/conflicting streams, truth isolation test |
| 8 | **V3** Multi-modal analysis | Viewer workspaces 3D Reconstruction, Tracking, Calibration, Defect Analysis | M4 | Linked evidence drill-down, unavailable states |
| 9 | **M5 / V4** Robustness, experiments | `experiments/` sweeps; live control under full sensor load; benchmark of both profiles (no benchmark script or workload-profile config exists yet) | M4, V3 | Seeded sweeps, live/replay badges, measured rates, VRAM, p95 latency |

## 5. Version control

| Tracked | Ignored (`.gitignore`, anchored to the repository root) |
|---|---|
| `config/` (incl. `runtime.yaml`, `scene_calibration.json`, `hit_classes.yaml`), code directories, `docs/`, `README.md`, `AGENTS.md`, `CLAUDE.md`, `assets/portal_scene.usd/.json`, `assets/subjects/rail_cart/`, `assets/environments/projectroom/derived/*.json` sidecars, `assets/environments/projectroom/room_unified.usdc` and the collision proxies, `assets/environments/projectroom/scan/` (Git LFS), all of `tests/` | `assets/environments/projectroom/derived/*.usdc` (re-derived), `/runs/`, `/preview/`, `/reports/`, `/wip/`, `/assets/wip/` |

History of moved files is kept by git (`git log --follow <file>`). The table of old and new paths of the 2026-12-17 restructure is in [FUSION_LOG.md](FUSION_LOG.md), where older entries keep the paths of their day.

**P0 safety net removed (2026-12-12):** after the refactoring P0–P5 was merged into `main`, the local-only P0 safety net (a recorded-run replay fixture with golden results, a scene snapshot and their tests) was deleted, as the user decided on 2026-12-12. No recorded-run golden or scene snapshot exists any more. Regression protection is the tracked unit suite only; Isaac-side behaviour is checked by explicit capture and scene runs whose evidence is recorded in FUSION_STATE.

Evidence that a handoff relies on is summarised in FUSION_STATE with paths and numbers, because `reports/` and `preview/` exist only on the machine that produced them.
