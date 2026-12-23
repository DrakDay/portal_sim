# Developer guide

For an engineer who is new to this repository. It explains what the system does, how one cart pass travels
through the code, which decisions shaped it and how to change it safely. Requirements and measured data are in
[PROJECT_SPEC.md](PROJECT_SPEC.md); the full design with every interface and acceptance criterion is in
[SENSOR_FUSION.md](SENSOR_FUSION.md); the directory layout and dependency rules are in
[PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md); what works today is in [FUSION_STATE.md](FUSION_STATE.md). This guide
links to them instead of repeating them.

Contents: [1 What it does](#1-what-it-does) · [2 Processes and data flow](#2-processes-and-data-flow) ·
[3 Conventions](#3-conventions-everything-relies-on) · [4 One pass, end to end](#4-one-pass-end-to-end) ·
[5 Entry points](#5-entry-points) · [6 Package tour](#6-package-tour) · [7 Data contracts](#7-data-contracts) ·
[8 Fusion algorithms](#8-fusion-algorithms) · [9 Design decisions](#9-design-decisions-and-trade-offs) ·
[10 Configuration](#10-configuration-and-dependencies) · [11 Tests](#11-tests) · [12 Debugging](#12-debugging) ·
[13 Extending](#13-extending-the-system) · [14 Real sensors](#14-connecting-real-sensors) ·
[15 Limitations](#15-known-limitations-and-failure-modes) · [16 Glossary](#16-glossary)

## 1. What it does

A rail cart rolls once through an arch portal that carries nine instruments: two Ouster OS0-64 LiDARs, three
Basler RGB cameras (top, left, right), two FLIR A70 thermal cameras and two passive acoustic cameras. From that single pass the system must report, for a downstream workflow, which part of the cart
is defective, with evidence.

Today everything upstream of the report is simulated in Isaac Sim 6.3 and everything downstream is real code:

| Step | Where | State |
|---|---|---|
| Lab scene: scanned room (3D Gaussian splat), measured rails and portal, one editable mesh cart | `sim/scene_builder/` | done |
| One pass recorded by all instruments on one timeline | `sim/acquisition/`, `synth/` | done (thermal and sound are synthetic) |
| Geometry and motion of the cart from the two LiDARs | `fusion/lidar/` | done |
| Colour and temperature of the cart surface | `fusion/rgb/`, `fusion/thermal/` | done (temperatures are placeholder values) |
| Abnormal sound per axle end | `fusion/acoustic/` | done (sound levels are placeholder values) |
| Alert: defect type, component, location, evidence | `fusion/decision.py` | thermal and sound rules |
| Metrics against truth | `evaluation/` | done for the above |
| Live and replay viewer in the browser | `backend/`, `frontend/` | eight pages, light and dark |

The real rig is being procured. The code is arranged so that a recorder for the real sensors replaces `sim/` and
nothing else changes (section 14).

## 2. Processes and data flow

Three processes exist at run time. Only the first needs Isaac Sim and a GPU.

```mermaid
flowchart LR
    subgraph P1[Isaac Sim process: sim/]
        SCENE[portal_scene.usd] --> PASS[CaptureSession / LiveSession<br/>one pass on one timeline]
    end
    PASS -->|RunWriter| RUNS[(runs/pass_XXXX)]
    PASS -. live channel: meta, scan, frame, status .-> LINK
    LINK -. control channel: start, pause, reset, speed, view, camera .-> PASS
    subgraph P2[Backend process: python -m backend]
        LINK[sources/live.py or sources/replay.py] --> GW[app.Gateway]
        GW --> STATE[state.GatewayState<br/>browser events, device health]
        GW --> FW[fusion_worker.FusionWorker<br/>fusion.online.OnlineLidarFusion]
        STATE & FW --> HUB[api/hub.BrowserHub]
        HUB --> HTTP[api/server: HTTP + SSE]
    end
    RUNS --> LINK
    subgraph P3[Browser]
        FE[frontend/]
    end
    HTTP --> FE
    RUNS --> OFF[tools/run_fusion.py] --> OUT[(results.json, cart_cloud.npy, alert.json)]
    OUT --> EV[evaluation/*] 
    RUNS -->|truth/| EV
```

Dependencies between the packages point one way (the table and the tests that enforce it are in
[PROJECT_STRUCTURE.md §1](PROJECT_STRUCTURE.md#1-layers-and-dependency-rules)):

```mermaid
flowchart BT
    CORE[portal_core]
    SYN[synth] --> CORE
    SIM[sim] --> CORE & SYN
    FUS[fusion] --> CORE
    EVAL[evaluation] --> CORE & FUS
    BE[backend] --> CORE & FUS
    TOOLS[tools] --> SIM & FUS & EVAL & CORE
```

## 3. Conventions everything relies on

- **One frame.** World equals portal: origin where the portal section meets the track centreline, `z = 0` at the
  rail top, `+X` along the track, `+Y` left, `+Z` up, metres. The cart travels along `-X` by default
  (`config/sensors/capture.yaml` `pass.x_start` 0.8 to `x_end` -0.8; recordings before pass_0019 travel along `+X`).
  LiDAR points are stored in the sensor frame and moved to the portal frame with the recorded
  `calibration.<sensor>.sensor_to_portal`. The *cart frame* used by fusion is the portal frame shifted along X by
  the estimated displacement of the cart.
- **One time base.** Seconds as `float64`, relative to the start of the pass, for every stream and for every LiDAR
  point (`LIDAR_DTYPE` field `t`). Never `float32`. Raw device clocks are kept next to it. Samples rendered by RTX
  are stamped with the time of the scene state they show. Every simulator time is the physics clock
  (`sim/runtime.py` `sim_now()`), on which RTX stamps carry no render delay, so nothing is subtracted
  (SENSOR_FUSION "Time base: render-state time").
- **Single Pass.** One pass is one Isaac Sim process, one USD stage, one continuous timeline. Streams are never
  recorded in separate runs and combined.
- **Instrument ids** come from `config/sensors/sensors.yaml` `instances` (`lidar_left`, `rgb_top`, `thermal_right`, ...).
  Code never lists them; it reads them from configuration or from the manifest of a recording.
- **Truth is separate.** What the simulator knows and a real sensor would not (cart trajectory, which prim a ray
  hit, part temperatures, injected faults) is written under `runs/<pass>/truth/` and in manifest keys that the
  observation reader hides. Only `evaluation/` reads it.
- **No numbers in code.** Geometry, rates, thresholds, ports and paths come from `config/`. When a recording is
  replayed, calibration and device parameters come from its manifest, not from the working tree.
- **Loopback only.** Every server binds to 127.0.0.1. The frontend talks to the backend only.

## 4. One pass, end to end

### 4.1 Scene (once, and after configuration changes)

`sim/scene.py` parses options and calls `sim.scene_builder.build.run`. `make_context` (`context.py`, pure) resolves
configuration and paths before Isaac Sim starts; `build(ctx)` then composes the stage in a fixed order: derived
lab assets (`environment/gaussians.py` removes the scanned cart from the splat), lights
(`environment/stage.py`), instruments (`portal/`), the cart (`cart/build.py` references the frozen asset), the
room splat (`environment/stage.py`), the unified room mesh (`environment/room_unified.py`), visibility rules
(`visibility.py`), the audience camera (`presentation_camera.py`), checks (`checks.py`) and export
(`export.py`) to `assets/portal_scene.usd`.

The room reaches the stage as **one** committed mesh (`assets/environments/projectroom/room_unified.usdc`), which is at once the
LiDAR reflector, the robot's collision geometry and the clearance geometry for the portal members. Until
2026-12-18 it was two generated meshes with different parameters, and the rails and the portal frame were
subtrees of their own; they are now named meshes of that one asset, picked out by
`lab_room.room_unified.groups` wherever something still has to tell them apart (hit classes, thermal
emissivities, the clearance table).
`run()` adds the preview renders (`preview.py`) and writes the JSON sidecar with the resolved configuration, its
hashes and the clearance report.

### 4.2 Capture

`sim/capture.py` builds configuration overrides from its options (`portal_core/simulator_cli.py`) and runs one
`CaptureSession` (`sim/acquisition/session.py`):

1. `PassPlan.from_config` (`plan.py`, pure) fixes the timeline: update rate, warm-up, travel, tail, and the cart
   position at every update.
2. Sensors are attached to the stage: RTX LiDARs with attributes from `lidar/rtx_attributes.py`, RGB render
   products (`rgb.py`), thermal instance-segmentation cameras (`thermal.py`).
3. During warm-up `RenderLatencyProbe` measures how many updates the render pipeline lags.
4. `drive_pass` (`plan.py`) runs the loop: set the cart pose for the next step, `app.update()`, let the writer
   callbacks deliver data. It releases the timeline and the live publisher on every exit path.
5. LiDAR returns go through `ReturnProcessor` (`lidar/returns.py`, pure): returns that hit the splat are re-cast
   against the proxy meshes (`lidar/raycast.py`, GPU), bodies of the other LiDARs are applied, range noise is
   added from a seeded generator. `ScanWorker` does this off the simulation loop.
6. Thermal frames are synthesised from the instance image and `config/sensors/temperatures.yaml`
   (`synth/thermal.py`, `synth/thermal_parts.py`).
7. `RunWriter` (`portal_core/runs/writer.py`) writes observations and, separately, truth.

`sim/live.py` does the same with `LiveSession` (`sim/liveview/session.py`): the stage is loaded once and each
pass is an *acquisition epoch* on one continuous timeline, started and stopped by commands from the browser.
Scans, display frames and status go out on the live channel while the pass is also written to `runs/`.

### 4.3 Fusion

`OnlineLidarFusion.process(scan)` (`fusion/online.py`) is called once per LiDAR scan, by `backend/fusion_worker.py`
(live and replay) and by `tools/run_fusion.py` (offline). Each scan is finished within one scan period (100 ms at
10 Hz); the stages are listed in section 8. RGB and thermal frames enter through `add_frame`.

### 4.4 Viewer

```mermaid
sequenceDiagram
    participant B as Browser
    participant G as backend (Gateway)
    participant S as sim/live.py
    B->>G: GET / , /api/config, /api/events (SSE)
    G-->>B: snapshot
    B->>G: POST /api/sim {action: start, options}
    G->>S: starts the process (SimLauncher)
    S-->>G: live channel: meta (epoch 1)
    G-->>B: meta
    B->>G: POST /api/control {cmd: start}
    G->>S: control channel: start
    S-->>G: ack (after the loop applied it)
    G-->>B: ack
    loop every LiDAR scan (10 Hz per LiDAR)
        S-->>G: scan, frames, status
        G-->>B: scan preview, frame, status, health
        G->>G: FusionWorker: OnlineLidarFusion.process
        G-->>B: fusion (every scan), fusion_cloud (throttled)
    end
    S-->>G: status: completed
```

Replay uses the same messages: `ReplaySource` (`backend/sources/replay.py`) reads a recorded pass and emits
`meta`, `scan`, `frame`, `status` in acquisition order, with the same state machine plus `seek`.

### 4.5 Evaluation

`evaluation/*.py` compare the outputs of fusion with truth after the fact: LiDAR report (`m1_lidar.py`), colour
(`colour_accuracy.py`), temperature and hotspots (`thermal_accuracy.py`), alerts (`alert_accuracy.py`),
time stamps (`render_latency.py`), and two studies that need no recording (`motion_robustness.py`,
`icp_benchmark.py`).

## 5. Entry points

All are run from the repository root with `& "$env:ISAAC_SIM_DIR\python.bat" <command>`; each prints its options
with `--help`.

| Command | Isaac Sim | Purpose | Writes |
|---|---|---|---|
| `sim\scene.py [--rebuild-gs] [--rebuild-cart] [--no-preview]` | yes | Build the stage | `assets/portal_scene.usd/.json`, `preview/` |
| `sim\capture.py [--empty] [--defect T:AXLE:SIDE:DC] [--speed] [--rgb off] [--live] [--profile]` | yes | Record one pass | `runs/pass_XXXX/` |
| `sim\live.py [--defect ...] [--speed] [--rgb off] [--profile]` | yes | Passes on command from the viewer | `runs/pass_XXXX/` per pass |
| `-m backend (--live \| --replay PASS) [--background PASS] [--rate] [--no-fusion] [--port] [--profile]` | no | Web backend and viewer | logs under `wip/data/gateway_logs/` when redirected |
| `tools\run_fusion.py (--replay PASS \| --live) [--background PASS] [--rate] [--set KEY=VALUE]` | no | Fusion without the viewer | `<output root>/<pass>/fusion_online_*/` |
| `tools\pointcloud_view.py PASS [--cart-cloud FILE]` | no | Self-contained HTML point-cloud viewer (may colour by truth hit class) | `<output root>/<pass>/viewer_*/` |
| `tools\bench_fusion.py --replay PASS` | no | Time per fusion stage | optional JSON |
| `tools\profile_report.py SESSION [--pass] [--compare]` | no | Report of a profiler session | `report.md`, `summary.json`, merged trace |
| `tools\check_render_latency.py PASS...` | no | Are streams stamped with the time they show? | optional JSON |
| `tools\export_colour_reference.py --output FILE` | no (needs `pxr`) | Cart geometry and materials for the colour and thermal evaluation | `.npz` |
| `tools\thermal_batch.py --output DIR` | yes | Record the fault batch, one process per pass, resumable | passes under `DIR` |
| `tools\audit_scene.py`, `tools\open_scene.py`, `tools\validate_cart.py` | yes | Audit the stage, open it in the Isaac Sim UI, compare the cart with reference views | reports, previews |
| `evaluation\m1_lidar.py --cart PASS --empty PASS`, `alert_accuracy.py PASS...`, `thermal_accuracy.py --batch DIR ...`, `colour_accuracy.py ...`, `motion_robustness.py`, `icp_benchmark.py ...` | no | Metrics against truth | `<output root>/...` |
| `-m unittest discover -s tests` | no | The test suite | nothing |

## 6. Package tour

### `portal_core/`: contracts

No Isaac Sim, no dependency on any other package of the project. If two layers must agree on something, it is
defined here.

| Sub-package | Holds | Start reading at |
|---|---|---|
| `config/` | `load_config()` returns a frozen, typed `Config`. `schema/` has one module per YAML file; `validation.py` holds rules that span files; `resources.py` (`ResourceRoots`) keeps recordings, outputs, lab assets and the source scan apart | `loader.py` |
| `runs/` | Layout of `runs/<pass_id>/`. `reader.Run` is the observation reader (manifest allowlist `OBSERVATION_MANIFEST_KEYS`); `writer.RunWriter` writes observations and is the only writer of truth; `truth.py` names truth files and hit classes | `reader.py` |
| `sensors/` | Per-modality formats: `lidar.py` (`LidarProfile`, device parameters from the manifest first), `rgb.py`, `thermal.py` (radiometric encoding, thermal layer, part association), `image_stream.py` (`FrameSchedule`, `DeliveryGate`, `PngSink`, `JpegPublisher`), `instruments.py` | `thermal.py` docstring |
| `calibration/` | `pinhole.py`: the one camera model (intrinsics, OpenCV distortion, `project_points`, `pixel_ray`); `presentation.py`; `scene_baseline.py` (tracked expected sensor poses) | `pinhole.py` |
| `live/` | `channel.py` (`LivePublisher`, `LiveSource`, `SubscriberQueue`), `control.py` (commands, state machine, `ControlServer`, `ControlClient`, `Pacer`), `metrics.py` (`RtfMeter`, `RateMeter`) | `control.py` |
| `profiling/` | Opt-in profiler: `recorder.py` (`Profiler`, sessions), `analysis.py`, `live_stats.py` | `recorder.py` |
| `simulator_cli.py` | Options of `sim/capture.py` and `sim/live.py`, the `--defect` format, the launch options the browser may send | whole file |

### `sim/`: Isaac Sim side

Entry points are thin; the work is in three packages. Modules whose docstring says "pure" import neither Isaac
Sim nor USD and have unit tests (`plan.py`, `lidar/returns.py`, `scene_builder/portal/placement.py`,
`scene_builder/context.py`, `scene_builder/cart/frozen_asset.py`, ...). The rest cannot be imported outside Isaac
Sim and is checked by explicit simulation runs.

### `synth/`: generation-side synthesis

`thermal.py` (`ThermalSynthesizer`) turns an instance image into a radiometric frame using the per-part
temperature and emissivity of `thermal_parts.py`; `thermal_fault_batch.py` plans a seeded batch of faults. It may
read generation data; nothing on the observation side imports it.

### `fusion/`: inference

Inputs are scans, frames and the manifest of a pass; outputs are plain dictionaries and arrays. It imports only
`portal_core`. See section 8.

### `evaluation/`: metrics

The only package that may import `portal_core.runs.truth` or open `truth/`.

### `backend/`: web backend

`__main__.py` wires the pieces. `app.Gateway` owns one source (`sources/live.LiveLink` or
`sources/replay.ReplaySource`), `state.GatewayState` (pure: messages in, browser events and device health out),
`fusion_worker.FusionWorker` (fusion on its own thread with an unbounded scan queue, so no browser can make fusion
lose a scan) and `api/hub.BrowserHub` (one queue per browser, latest sample of each stream). `api/server.py`
serves the frontend files, the JSON API and the event stream with the standard library: one route is one
method of `ViewerHandler`, listed in its `GET_ROUTES` / `POST_ROUTES`. `client_config.py`
assembles what the browser needs before it draws; `sim_launcher.SimLauncher` starts and stops `sim/live.py`;
`profile_history.py` serves saved profiler sessions and `inspection_history.py` archived inspections. The backend relays and never computes a fusion quantity.

### `frontend/`: browser

Plain scripts loaded by `index.html` in dependency order into one global scope; no modules, no build step, no
external resources. `logic/` holds pure functions that are also loaded by Node in the tests (projection with the
same camera model as `portal_core/calibration/pinhole.py`, layer state, the steps of an inspection, names in Chinese,
performance page layout). `shell/` holds shared state, navigation, the time bar and the simulator controls, `render/`
the drawing, `pages/` one script per page, `app.js` the event wiring.

A page is registered in three places: its `<main id="page-...">` in `index.html`, its entry in `PAGES`
(`shell/state.js`) and its render function in `pages/`. A button names what it does in `data-act="name:argument"`, which
runs `ACTIONS.name`. `tests/unit/frontend/test_page_wiring.py` compares these lists.

### `tools/` and `tests/`

`tools/` are scripts for an operator; they may use every package. `tests/` is described in section 11.

## 7. Data contracts

**Recorded pass** (`runs/<pass_id>/`, written by `RunWriter`):

| Path | Content |
|---|---|
| `manifest.json` | `schema`, `pass_id`, `streams`, `devices`, `calibration`, `time_base`, `scene`, `software`, `capture_diagnostics`, `created_utc` (visible to observers); `plan`, `resolved_config`, `truth_files` (hidden by `Run`) |
| `lidar_<side>/<t_start>.npy`, `scans.json` | One structured array per scan: `x, y, z, intensity` (float32), `ring` (uint16), `t` (float64 s), sensor frame; index of scans |
| `rgb_<position>/<t>.png`, `frames.json` | Lossless frames and their entries (sequence, time, acquisition identity) |
| `thermal_<side>/<t>.png` | uint16, 0.01 K per count, 0 = no data |
| `truth/` | `cart_trajectory.csv`, per-scan hit labels, thermal instance masks and events |

**Live channel** (`portal_core/live/channel.py`, TCP on loopback): `meta` (the observation manifest of an epoch),
`scan`, `frame` (JPEG for display, or an instrument frame), `status`, `end`. Queues are bounded per kind; display
frames may be dropped and are counted, scans and `meta` are not dropped.

**Control channel** (`portal_core/live/control.py`): JSON lines. Simulator commands `start, pause, resume, reset,
speed, view, camera, shutdown`; the browser may send all but `shutdown`, plus `seek` for a replay. States
`idle -> running <-> paused -> completed`; `reset` returns to `idle` and starts a new epoch. A command is
acknowledged only after the simulation loop applied it.

**Acquisition identity.** Every message carries `generation` (one simulator or replay source) and `epoch` (one
pass). The backend and the frontend drop anything that does not belong to the current acquisition, so a late
frame of the previous pass never appears in the new one.

**Backend API** (`backend/api/server.py`): `GET /` and `/frontend/...` (static files; `/viewer/...` is an alias),
`GET /api/config`, `/api/snapshot`, `/api/runs`, `/api/sim`, `/api/profiles[...]`,
`/api/inspections[...]`, `GET /api/events` (server-sent
events: `snapshot, meta, status, health, scan, frame, fusion, fusion_cloud, connection, source, ack, profile`),
`POST /api/control`, `/api/display`, `/api/source`, `/api/sim`. Details: SENSOR_FUSION §9.

**Alert** (`fusion/decision.py`, `ALERT_KEYS`, `DEFECT_KEYS`): `{pass_id, cart_id, timestamp, defects: [{type,
component, location, confidence, evidence}]}`. `confidence` is a score between 0 and 1, not a probability.

## 8. Fusion algorithms

One call of `OnlineLidarFusion.process` runs these stages. Parameters are in `config/fusion/fusion.yaml`; the precise
description of each stage, with its limits, is in SENSOR_FUSION "Implemented fusion algorithms".

| # | Stage | Code | What it does |
|---|---|---|---|
| 1 | Device profile and frame | `fusion/lidar/preprocessing.py` `ScanPreprocessor`, `portal_core/sensors/lidar.py` | Keep the rings and ranges the real device has, transform to the portal frame, crop to the corridor |
| 2 | Two LiDARs | (no separate step) | Both streams share one motion track and one cart model |
| 3 | Background | `fusion/lidar/background.py` `Background` | Remove points whose voxel is occupied in an empty-track pass |
| 4 | Motion | `fusion/lidar/motion.py` `MotionEstimator` | Speed along the track: profile correlation with the previous scan to start, then registration of the scan against the accumulated model over a search window |
| 5 | Accumulation | `fusion/lidar/accumulation.py` `CartAccumulator` | Move every point to the cart frame with its own time stamp, keep one point per voxel, count scans per voxel |
| 6 | Dimensions | `cloud_dimensions`, `cart_bbox_portal` | Robust length, width, height from percentiles; bounding box in the portal frame |
| 7 | Time alignment | `fusion/online.py`, `fusion/projection.py` `nearest_frame` | Displacement reported at the end of each scan window; the frame nearest in time is chosen for stages 8 and 9 |
| 8 | Colour | `fusion/rgb/colouring.py` `RgbColouriser`, `fusion/rgb/frames.py` `FrameStore` | Project cart points into the RGB frames with motion compensation and a z-buffer for occlusion, sample, keep a robust colour per voxel; frames decode off the scan path and scans wait for their frame without blocking |
| 9 | Temperature and hotspots | `fusion/thermal/mapping.py` `ThermalMapper`, `fusion/thermal/hotspots.py` `detect_hotspots` | The same projection on radiometric frames, robust temperature per voxel, connected hot voxels, association with the nominal position of a part |
| 10 | Decision | `fusion/decision.py` `decide` | Hotspots to defects by rule per component, one defect per location, score from the excess over the threshold |

Shared parts: `fusion/voxel_grid.py` (packed voxel keys, dense occupancy grid), `fusion/projection.py` (projection,
occlusion and sampling used by stages 8 and 9), `fusion/compute/` (`ComputeBackend` runs the registration scores
on NumPy or, when `compute.backend: gpu` and NVIDIA Warp is available, on the GPU with identical results).

A failure in stage 8 or 9 is logged and reported in the result; geometry, motion and the alert are still emitted.

## 9. Design decisions and trade-offs

| Decision | Why | Cost |
|---|---|---|
| Single Pass: all streams from one run | Streams of separate runs are not synchronised; splicing them would hide timing errors | The simulation runs below real time with all instruments on |
| LiDAR does not use returns from the splat; they are re-cast against a mesh proxy of the room | Splat returns jump by centimetres from scan to scan on a static scene | A proxy mesh must be generated and kept in step with the splat (`signatures.py`) |
| The cart is one frozen mesh asset, referenced by the scene | Appearance work is expensive and must not change by accident; defects are per-run overrides | Changing the generator needs an explicit `--rebuild-cart`; a drift signature warns in between |
| Time stamps name the scene state shown | RTX delivers frames late; without the correction LiDAR and truth disagreed by 34 ms | A probe runs during warm-up of every pass |
| Motion has one degree of freedom (along the track) | The cart is on rails; a 1-D search is exact and fast enough for 100 ms per scan | Sway, bounce and yaw are not estimated (section 15) |
| Truth is unreachable from inference by construction | Results must not depend on anything a real sensor does not give | Two readers of the same directory; tests that scan imports and strings |
| One typed configuration loader, no defaults in code | Wrong keys fail at start with the key path; recordings carry the configuration that made them | Adding a parameter touches YAML and schema |
| Backend on the standard library, frontend without a build step | No dependencies beyond the Python of Isaac Sim; works offline | Classic scripts share a global scope; load order matters (`tests/unit/frontend/test_page_wiring.py`) |
| Fusion runs in the backend process, on its own thread | Live and replay use the same code path; the browser only draws | The backend needs the CPU time of fusion |
| Derived outputs never go into a recorded pass | Recordings are evidence and are shared | Every tool has an `--output-root` |

## 10. Configuration and dependencies

`config/*.yaml`: `portal` (measured rig), `sensors` (the nine instruments), `cart_model`, `lab_room` (scan
registration, derived assets), `scene` (prim paths, lights), `presentation` (audience camera), `capture` (pass
plan, acquisition options), `fusion`, `evaluation`, `viewer` (backend and browser), `hit_classes`,
`temperatures` (placeholders), `cart_validation`, `runtime` (roots, ports, seed, profiler; empty by default),
plus `scene_calibration.json` (expected sensor poses). The schema of each file is the module of the same name in
`portal_core/config/schema/`. Precedence and the rules for adding a parameter: ENGINEERING_STANDARDS §1 and §2.

Parameters carry a comment naming their source (measurement, datasheet, user decision, placeholder). The bytes
of the configuration files are hashed into every manifest, so even a comment change gives new hashes.

Dependencies are those of the Python bundled with Isaac Sim 6.3 (3.12): numpy, scipy, Pillow, OpenCV, PyYAML,
and inside Isaac Sim `pxr`, `omni`, `isaacsim`, `warp`. There is no requirements file and no package build.
Optional: Node.js for the frontend logic tests; NVIDIA Warp outside Isaac Sim for the GPU kernels; `kiss_icp`,
`small_gicp`, matplotlib for `evaluation/icp_benchmark.py`; `psutil` for process samples of the profiler.

## 11. Tests

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                       # everything
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .      # one directory
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest tests.unit.fusion.lidar.test_motion     # one module
```

| Directory | Holds |
|---|---|
| `tests/unit/` | One module at a time, mirroring the source tree; synthetic inputs |
| `tests/integration/` | Publisher to backend to event stream; a synthetic recorded pass through `tools/run_fusion.py` and `evaluation/m1_lidar.py`; camera placement to browser layers |
| `tests/regression/` | New code against frozen copies of the code it replaced, bit for bit (LiDAR return processing, vectorised fusion stages, shared projection) |
| `tests/architecture/` | Rules about the repository: layer dependencies, no cycles, Isaac and truth isolation, one YAML reader, prim path convention, portable tracked files, layout of the tests |
| `tests/fixtures/` | Synthetic data builders and fakes. Tests import helpers from here and never from each other |

No test starts Isaac Sim, opens a recorded pass or asserts a wall-clock time (timing budgets are opt-in with
`PORTAL_SIM_PERF_TESTS=1`). Tests that need Node, Warp with CUDA or the optional ICP packages skip with a reason.
Code that only runs inside Isaac Sim (`sim/acquisition/session.py`, `rgb.py`, `thermal.py`, `lidar/raycast.py`,
`sim/liveview/`, most of `sim/scene_builder/`) has no unit tests; it is checked by simulation runs whose evidence
is recorded in FUSION_STATE.

A test is never weakened to make a change pass. When a behaviour changes on purpose, the expected value changes
in the same commit, with the reason.

## 12. Debugging

| Question | Tool |
|---|---|
| Does fusion give the same numbers after my change? | `tools\run_fusion.py --replay PASS --rate 0 --background PASS --output-root DIR` twice and compare `results.json`, `cart_cloud.npy`; a replay is deterministic apart from the timing fields |
| What do the LiDARs see? | `tools\pointcloud_view.py PASS` writes a self-contained HTML viewer; colour mode "hit (truth)" shows which prim each ray hit |
| Which stage is slow? | `tools\bench_fusion.py --replay PASS` (per stage, against `lidar_online.latency_budget_s`) |
| Where does the time of a live pass go? | Start with `--profile` (backend, `sim/capture.py` or `sim/live.py`); `tools\profile_report.py SESSION --pass PASS`; open the merged trace in ui.perfetto.dev. The viewer has a performance page |
| Why is a stream shown as stale or missing? | `GET /api/snapshot` (`health` per device: nominal and measured rate, gaps, age); thresholds in `config/ui/viewer.yaml` |
| The viewer shows nothing | Backend log; `GET /api/config`; the browser console. A live backend without a simulator shows how to start one |
| A configuration error at start | The message names the full key and the file; fix the YAML or the override |
| `[cart] WARNING: cart sources ... changed` during a scene build | A generator file of the frozen cart differs from the one the asset was frozen with (section 9, PROJECT_STRUCTURE §3) |
| An architecture test fails | Read its message: it names the file and the import or string that breaks the rule. Do not add an exception without a reason in the test |

Logs: library code uses `logging` with one logger per module; entry points configure it. The backend writes to
the console; when it is started detached, redirect it to `wip/data/gateway_logs/`.

Intermediate files of an investigation go under `wip/` (ignored by git), never into `runs/`.

## 13. Extending the system

The table "Where new code goes" in [PROJECT_STRUCTURE.md §2](PROJECT_STRUCTURE.md#where-new-code-goes) names the
place for each kind of change. Three examples in more detail.

**A parameter.** Add it to `config/<file>.yaml` with a source comment and to the dataclass in
`portal_core/config/schema/<file>.py` (types from `field_types.py` carry the range check). If it must agree with
another file, add the rule to `portal_core/config/validation.py`. Read it from the `Config` object or from the
plain mapping `Config.as_dict()` that fusion receives. `tests/architecture/test_config_access.py` fails while no
production code reads it.

**A fusion stage.** Write it as a class or function in `fusion/<modality>/` that takes arrays and plain
dictionaries, and call it from `OnlineLidarFusion.process` behind an `enabled` switch of `config/fusion/fusion.yaml`.
Follow stages 8 and 9: a failure is caught in `online.py`, logged, counted and reported in the result, and never
stops geometry. Put anything the backend must relay into the result dictionary; the backend adds it to the
`fusion` event without interpreting it (`backend/fusion_worker.py`). Unit-test it with synthetic arrays
(`tests/fixtures/` has cameras, images and clouds), and measure it with `tools/bench_fusion.py` against the
100 ms budget.

**The acoustic modality** is a worked example of a full one. Contract in `portal_core/sensors/acoustic.py`, sources
and levels in `config/sensors/sounds.yaml` (generation only), synthesis in `synth/acoustic.py`, capture on a worker
thread in `sim/acquisition/acoustic.py`, beamforming and evidence in `fusion/acoustic/`, rule in `fusion/decision.py`,
and one test through the whole chain in `tests/integration/test_sound_to_alert.py`.

## 14. Connecting real sensors

Fusion, evaluation, backend and frontend depend on two interfaces of `portal_core`, not on the simulator
(`tests/architecture/test_layer_dependencies.py` keeps it so). A recorder for the real rig is a new top-level
package that provides one or both:

1. **Recorded passes.** Write `runs/<pass_id>/` with `portal_core.runs.RunWriter`: LiDAR scans as `LIDAR_DTYPE`
   arrays in the sensor frame with per-point times, frames with their entries, and a manifest with `streams`,
   `devices` (the hardware parameters fusion needs: channels, minimum range, rotation rate, beam elevations),
   `calibration` (`sensor_to_portal` per LiDAR; intrinsics, distortion and pose per camera, in the format of
   `portal_core/calibration/pinhole.py`) and `time_base`.
2. **Live channel.** Publish the same content with `portal_core.live.LivePublisher` (`set_meta`, `publish_scan`,
   `publish_frame`, `publish_status`) and answer the commands of `portal_core/live/control.py`. The backend then
   shows the rig exactly as it shows the simulator.

What the real rig must supply that the simulator has for free: a common clock for all instruments (the time base
is one `float64` axis; clock offset and drift are not corrected by fusion today), extrinsic calibration to the
portal frame, lens distortion (the model is OpenCV pinhole with k1, k2, p1, p2, k3), and an empty-track
recording for the background model. Truth does not exist on the real rig: `evaluation/` then needs reference
measurements instead, and the `truth/` directory stays empty.

## 15. Known limitations and failure modes

The current list with numbers is in FUSION_STATE "已知限制". In short:

- The thermal evaluation is circular: synthetic frames and detection thresholds come from the same placeholder
  temperatures. It shows that the pipeline is consistent, not that it works on real thermal images.
- Motion is estimated along the track only. Lateral sway widens the fused cart; yaw degrades the speed estimate
  (`evaluation/motion_robustness.py` quantifies it on synthetic data).
- Fusion does not correct clock offset or drift between instruments, and does not register the two LiDARs to
  each other; it uses the recorded calibration.
- Replay of a pass with three 5 MP cameras runs below real time because of PNG decoding; a seek re-runs fusion
  from the start of the pass.
- All performance numbers are from a desktop workstation, not from the target embedded computer.
- Isaac Sim renders with DLSS in performance mode by default; recorded RGB frames were made with it.
- The cart asset is not byte-reproducible: two builds from identical inputs give the same geometry and the same
  textures but a different `.usd` encoding, so `cart_asset_sha16` identifies a file and the drift signature in
  `portal_sim:cart_sources` identifies the content.
- A colour or thermal evaluation of a recording made before 2026-12-17 needs a cart reference exported from the
  asset of that day, because the recording carries the cart asset hash of the time.

## 16. Glossary

| Term | Meaning |
|---|---|
| Pass | One traversal of the cart, recorded as `runs/pass_XXXX/` |
| Acquisition epoch | One pass inside a live session; `reset` starts the next. With `generation` it forms the acquisition identity |
| Empty-track pass | A pass with the cart invisible; the background model of fusion is built from it |
| Portal frame, cart frame | Section 3 |
| Render-state time | Time of the scene state an RTX sample shows; the time base of all recorded samples |
| Option A (real time) | Each LiDAR scan is processed within one scan period |
| 3DGS, splat | The scanned lab as 3D Gaussians (NuRec); shown to cameras, not used for LiDAR returns |
| Frozen cart | `assets/subjects/rail_cart/rail_cart.usd`, generated once and referenced by the scene |
| Truth | Anything only the simulator knows; under `truth/` and hidden manifest keys |
| M0 ... M5 | Sensing milestones: scene audit, dual LiDAR, RGB alignment, thermal and acoustic, nine-stream fusion, robustness (PROJECT_STRUCTURE §4) |
| V0 ... V4 | Viewer milestones: inventory, live viewer, replay and Fusion Lab, multi-modal analysis, experiments |
| T0 ... T7 | Work packages of M3 thermal: contract (T0), synthesis (T1), capture and live (T2, T3), fusion (T4), viewer (T5), fault batch and evaluation (T6, T7) |
| D1 ... D9 | User decisions for M3 thermal of 2026-12-14 (PROJECT_SPEC, section on the FLIR A70) |
| P0 ... P5, A1 ..., B1 ... | Phases and audit findings of the 2026-12-12 refactoring. Historical: they appear only in code comments and FUSION_LOG |
| Gateway | The class `backend.app.Gateway`, the configuration key `runtime.gateway` and the profiler process name; all of them mean the package `backend/` |
| Viewer | The web frontend with the backend that serves it |
