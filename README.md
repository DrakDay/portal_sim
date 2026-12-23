# Rail Cart Inspection Portal

A simulated trackside inspection station for rail carts. It includes the multi-sensor fusion pipeline, the
re-inspection workflow with a quadruped robot, and the browser viewer. These are meant to run later on the real rig.

A cart rolls once through a gantry that carries nine instruments. The system builds a coloured, temperature-mapped
3D model of the cart and detects overheated bearings and wheels and abnormal sound at each axle end. It then decides
whether to send a robot to photograph the parked cart, and archives an inspection report. Everything upstream of
the report is simulated in NVIDIA Isaac Sim 6.3; everything downstream is ordinary Python and JavaScript that also
runs on recordings, without Isaac Sim.

Contents: [What it does](#what-it-does) · [The rig](#the-rig) · [Architecture](#architecture) ·
[One inspection, end to end](#one-inspection-end-to-end) · [Fusion methods](#fusion-methods) ·
[Inspection and decision](#inspection-and-decision) · [Viewer](#viewer) · [Getting started](#getting-started) ·
[Commands](#commands) · [Configuration](#configuration) · [Data formats](#data-formats) · [Tests](#tests) ·
[Debugging](#debugging) · [Performance](#performance) · [Limitations](#limitations) · [Roadmap](#roadmap) ·
[Real sensors](#connecting-real-sensors) · [Conventions](#conventions)

## What it does

| Step | Where | State |
|---|---|---|
| Lab scene: the scanned room (3D Gaussian splat), measured rails and gantry, one editable mesh cart, the robot (its dock is a position only) | `sim/scene_builder/` | done |
| One pass recorded by all nine instruments on one timeline | `sim/acquisition/`, `synth/` | done; thermal images and sound are synthetic |
| Geometry and speed of the cart from the two LiDARs | `fusion/lidar/` | done |
| Colour and temperature on the cart surface | `fusion/rgb/`, `fusion/thermal/` | done; temperatures are placeholder values |
| Abnormal sound per axle end | `fusion/acoustic/` | done; sound levels are placeholder values |
| Alert: defect type, part, location, evidence | `fusion/decision.py` | overheat and abnormal-sound rules |
| One inspection per pass: gaps, robot dispatch, report | `orchestration/`, `decision/`, `backend/inspection_host.py` | done; the robot's photographs are kept but not analysed |
| Robot re-inspection at fixed points, RGB and thermal | `sim/liveview/mission_*.py`, `sim/scene_builder/robot/` | done |
| Metrics against truth | `evaluation/` | done for geometry, colour, thermal, alerts, timing |
| Live and replay viewer | `backend/`, `frontend/` | eight pages, English, light and dark |

The real rig is being procured. A recorder for the real sensors is meant to replace `sim/` and nothing else
([Connecting real sensors](#connecting-real-sensors)).

## The rig

Nine fixed instruments on the gantry, plus the robot's own payload. Models and parameters live in
`config/sensors/`; the presentation camera of the viewer is separate and never counts as an instrument.

| Instrument | Count | Model (simulated) | Data | Used for |
|---|---|---|---|---|
| LiDAR | 2, one per side post | Ouster OS0-64 | 64 rings × 1024 columns at 10 Hz, per-point time | Cart geometry, speed, the 3D model everything else maps onto |
| RGB camera | 3: top beam, left, right | Basler ace 2 R a2A2448-23gcBAS | 2448 × 2048 (recording), 1224 × 1024 (live), 20 Hz | Colour of the 3D model, appearance |
| Thermal camera | 2, one per side | FLIR A70, 95° lens | 640 × 480 at 30 Hz, radiometric °C | Bearing and wheel temperature |
| Acoustic array | 2, one per side | placeholder, 64 microphones | 200 kHz converter, 50 kHz delivered, 0.1 s blocks | Abnormal sound per axle end |
| Robot PTZ payload | 1, on the quadruped | placeholder | RGB 1920 × 1080, thermal 640 × 512, 30 Hz video and stills | Re-inspection photographs at fixed points |

The pass plan (`config/sensors/capture.yaml`): the cart waits 1 s at x = +0.8 m, rolls at 0.25 m/s to x = −0.8 m,
where it parks, and the instruments record 0.3 s more. A fault is injected per pass, for example
`hot_bearing:1:left:40` (+40 °C at the left bearing of axle 1) or a noisy bearing or wheel at a chosen level.

## Architecture

Three processes run at once. Only the simulator needs Isaac Sim and the GPU.

```mermaid
flowchart LR
    CFG[config/*.yaml] -.-> SIM & FUS & BE
    subgraph P1[Isaac Sim process]
        SIM[sim/<br/>scene, pass, robot mission]
    end
    SIM -->|RunWriter| REC[(runs/pass_*)]
    SIM -. live channel: meta, scan, frame, status .-> BE
    BE -. control: start, pause, mission, view .-> SIM
    subgraph P2[Backend process: python -m backend]
        BE[backend/<br/>gateway, HTTP, SSE]
        FUS[fusion/<br/>geometry, colour, thermal, sound, alerts]
        ORC[orchestration/<br/>one inspection per pass]
        DEC[decision/<br/>rule, agent, operator, off]
        BE --> FUS --> ORC
        ORC <-->|view / decision| DEC
    end
    REC --> BE
    ORC --> RPT[(runs/inspections/)]
    BE --> FE[Browser<br/>frontend/]
    REC --> EVAL[evaluation/<br/>metrics against truth]
```

| Directory | What it holds | Start reading at |
|---|---|---|
| `config/` | Every parameter: measured geometry, sensors, pass plan, fusion, robot, inspection limits, viewer | `config/sensors/sensors.yaml` (the instrument list) |
| `portal_core/` | Contracts every layer shares: typed configuration, run layout, sensor data formats, camera model, live channel, inspection documents, profiler | `config/model.py`, `runs/reader.py`, `inspection/contracts.py` |
| `sim/` | Isaac Sim side: `scene.py` builds the stage, `capture.py` records one pass, `live.py` serves passes and robot missions on command | `liveview/session.py` |
| `synth/` | Generation-side signals: thermal frames from part temperatures, microphone signals from moving sound sources | `thermal.py`, `acoustic.py` |
| `fusion/` | Inference from observations only, one call per LiDAR scan | `online.py` |
| `orchestration/` | The inspection of one pass as a pure state machine: what the decision seat may see, every check on a robot request, budgets, the report | `inspection.py` |
| `decision/` | The decision seat: the rule (default), a language-model agent with the rule as fallback, the operator, off | `policy.py`, `agent.py` |
| `evaluation/` | Metrics against truth. The only code allowed to read truth | `alert_accuracy.py` |
| `backend/` | The local gateway (`python -m backend`): sources (live or replay), fusion worker, inspection host, HTTP API, server-sent events | `app.py`, `inspection_host.py` |
| `frontend/` | Static browser viewer, no build step | `app.js`, `shell/state.js` |
| `tools/` | Operator and diagnostic scripts | see [Commands](#commands) |
| `tests/` | Unit, integration, regression and architecture tests; none starts Isaac Sim | `tests/architecture/` |
| `assets/` | Scene, cart and room assets (large ones in Git LFS) | |
| `experiments/` | Frozen experiment plans read by evaluation scripts | |

Dependency rules are enforced by `tests/architecture/`: `fusion/`, `orchestration/` and `decision/` never import
Isaac Sim or the simulator, never read truth, and never read generation-side configuration (temperatures, sounds).
The viewer only displays; every number it shows is computed in the backend or in fusion.

## One inspection, end to end

```mermaid
sequenceDiagram
    participant B as Browser
    participant G as Backend
    participant S as Simulator
    participant D as Decision seat
    B->>G: New inspection (options)
    G->>S: start the simulator, then start a pass
    S-->>G: scans, frames, sound blocks, status (live channel)
    G->>G: fusion per scan: cart model, colour, temperature, sound, alert
    S-->>G: cart parked, gantry window sealed
    G->>D: inspection view (findings, gaps, robot, budget)
    D-->>G: dispatch to waypoints, or conclude
    G->>S: mission (checked: live source, budget, cart parked, waypoints, targets)
    S-->>G: robot walks, photographs at each point, returns to the dock
    G->>D: view with the mission outcome
    D-->>G: conclude
    G->>G: report.json and decisions.jsonl archived
    G-->>B: result page
```

1. **Scene.** `sim/scene.py` composes `assets/portal_scene.usd` once: lab splat with the scanned cart removed,
   lights, instruments, the frozen cart asset, one room mesh that serves as LiDAR reflector, robot collision and
   clearance geometry, the presentation camera and the robot.
2. **Pass.** `sim/live.py` loads the stage once; each pass is an acquisition epoch on one continuous physics
   timeline at 60 updates per second. Before every update the cart pose is set for the next step. RTX renders the
   LiDARs and cameras; writer callbacks deliver the data. LiDAR returns are re-cast against the room mesh and get
   seeded range noise; thermal frames are synthesised from instance masks and part temperatures; sound is
   synthesised from moving point sources. Everything is published live and, if chosen, written to `runs/`.
3. **Fusion.** The backend's fusion worker processes each LiDAR scan within one scan period and maps the RGB and
   thermal frames and the sound blocks onto the cart. Each fused result carries the current alert.
4. **Inspection.** When the cart has parked and fusion has caught up with the sealed window, the orchestrator puts
   a view to the decision seat. A dispatch request is checked and sent to the simulator; the robot walks to the
   requested points, aims its PTZ, photographs in RGB and thermal and returns. After each mission the seat is asked
   again, until it concludes or a limit ends the inspection.
5. **Report.** `runs/inspections/insp_<timestamp>/report.json` holds the findings, gaps, every decision round,
   the missions and their outcomes, the conclusion and the stated limits. It is written for every live pass,
   saved or not.

## Fusion methods

All in `fusion/`, called once per LiDAR scan (`OnlineLidarFusion.process`). Parameters in `config/fusion/fusion.yaml`.

| Stage | Method |
|---|---|
| Preprocessing | Device profile (ring subset, minimum range), sensor-to-portal transform, corridor crop |
| Object segmentation | Ground removed at the rail top, voxel connected components, the cart is the cluster that fits the measured envelope, sits over the track and moves along it; other objects (the robot) are tracked and kept out |
| Motion | Along-track only. Bootstrap by cross-correlating X-Z occupancy of successive scans; then scan-to-model registration (1-D search of the X correction that maximises voxel hits) and a median speed |
| Accumulation | Per-point motion compensation into the cart frame, 1 cm voxel model, voxels kept after two observations; robust extent and bounding box |
| RGB colour | Motion compensation to the frame time, calibrated projection with distortion, depth-scaled z-buffer occlusion, per-voxel running colour |
| Thermal | Same projection on radiometric frames; per-voxel median, 90th percentile and maximum over recent observations; 3D connected-component hotspots; association to nominal part positions; late frames are queued per camera and mapped when they arrive |
| Sound | Near-field delay-and-sum beamforming in 4 to 8 kHz on each array, non-negative separation of the sources per axle end, level converted to 1 m |
| Alert | Transparent per-defect rules: overheat needs thermal evidence, abnormal sound needs acoustic evidence; ambiguous association abstains; missing evidence is never counted as healthy. The score is how far a value exceeds its threshold, not a probability |

The along-track registration was compared with KISS-ICP and small_gicp on the same recordings (2026-12-14):
displacement RMSE 2.6 mm against 1.4 to 22 mm, about 3 ms per scan. It degrades on 16-channel data and loses
track at 75 % random dropout, where GICP stays stable.

## Inspection and decision

**States.** recording → awaiting perception → awaiting decision → mission → awaiting decision → … → archived, or
aborted (reset, new pass, source switch, shutdown, lost simulator).

**What the seat sees** (`orchestration/view.py`): findings with value, threshold, unit, score and evidence streams;
gaps (perception incomplete, thermal or acoustic missing, a camera that delivered nothing, an unattributed
candidate), each with a sentence, because missing evidence is never health; the robot's waypoints with the parts
each camera sees there (`covers`); the budget; the history of missions; earlier refusals. No truth, no paths, no
simulator state.

**Checks on a dispatch request**, in order: live source, robot enabled, mission budget left, cart parked, every
waypoint configured and named once, every target a finding of the view. A refusal goes back to the seat with the
reason. Rounds and time are bounded, so every inspection reaches exactly one end.

**Seats** (`robot.mission.trigger` in `config/platforms/robot.yaml`):

| Seat | Behaviour |
|---|---|
| `on_alert` (default) | The rule: when the gantry reports a defect, send the robot once to every waypoint; otherwise conclude |
| `agent` | A language model reads the view as JSON and answers with one JSON object. A failed, slow or unusable answer, or two refused requests, hands the round to the rule, and the rationale says so |
| `manual` | The operator's "Send robot" button, checked like any other request |
| `off` | Never dispatches |

The agent calls the local `claude` command line on this machine's own login, without tools, settings or repository
access. **The view's text leaves the machine.** To try it on one machine only, put the setting in an unversioned
overlay, for example `config/env/local_agent.yaml`:

```yaml
robot:
  mission:
    trigger: agent
inspection:
  agent_model: sonnet        # null = the command's default
```

and start with `$env:PORTAL_SIM_ENV = 'local_agent'`. Limits are in `config/inspection/inspection.yaml`: one mission
per pass, four decision rounds, 60 s per model call, 300 s per decision.

`tools\compare_seats.py` plays 18 made-up inspections through the real orchestrator per seat, with no simulator,
and counts missed waypoints, needless visits, uncovered parts the report does not name, misstated images, refusals
and fallbacks. On those made-up scenarios (three runs each, 2026-12-21) the agent missed none and made no needless
visit; the rule made eight needless visits. They are made-up scenarios, not field data.

## Viewer

Open `http://127.0.0.1:8780/` once the backend runs. Every server binds to 127.0.0.1 only.

| Page | Shows |
|---|---|
| New inspection | Cart or empty track, faults per axle end (click a wheel), speed, cameras, performance recording, saving; the command line it runs |
| Pass | One large picture and a strip of the others (instruments, simulator view, fused cloud, top view); findings and charts over time |
| Re-inspection | The robot's walk on the map, the PTZ camera and thermal, each waypoint's state and aim |
| Result | The archived inspection: findings, the robot's photographs, why each decision was made, the report's limits |
| Fusion | The fused 3D cloud (colour, temperature, by LiDAR, range), layers (hotspots, sound markers, fields of view, blind spots), evidence per finding, axle-end sound levels |
| Sensors | Each instrument large, its health (rate, gaps, delay), mounting and intrinsics, spectrum for the arrays |
| History | Every archived inspection and recording, filterable; replay or open the result |
| Performance | Time per simulator update by part, slowest updates, end-to-end delays, threads; live or a saved session; the robot's mission on a light band |

Pass, Re-inspection, Fusion and Sensors share a time bar. A recorded pass can be replayed, paused and sought; a
live pass cannot be sought. Keys 1 to 7 open the pages.

## Getting started

**Requirements**

- Windows with PowerShell; the commands below are written for it.
- NVIDIA Isaac Sim 6.3 with an RTX GPU, and `ISAAC_SIM_DIR` set to its directory. Every command uses the Python
  bundled with Isaac Sim (`python.bat`, Python 3.12), which already has numpy, scipy, Pillow, OpenCV and PyYAML.
  Nothing is installed with pip. Videos use the H.264 encoder that is part of Windows.
- Git LFS for the large assets: `git lfs install` once, then `git lfs pull` in a fresh clone. Without it the scan
  and room meshes arrive as text pointers and the scene cannot be built.
- Optional: Node.js (frontend logic tests, skipped without it); NVIDIA Warp (GPU kernels for fusion, NumPy
  otherwise); the `claude` command line, logged in, for the agent seat.

**What a clone contains**

| | Where it comes from |
|---|---|
| Lab scan and room meshes | Git LFS (~270 MB). Captured once or modelled by hand; nothing can regenerate them |
| Three derived splats (`assets/environments/projectroom_gs_*.usdc`, 474 MB) | Re-derived on the first scene build from the parameters and source hashes in their sidecars |
| Recorded passes (`runs/`) | Not in the repository. Record one, or copy one in; replay needs at least one |

**First run**

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests     # a few minutes, no Isaac Sim
& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py                     # build assets/portal_scene.usd (minutes, GPU)
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live                # then open http://127.0.0.1:8780/
```

In the viewer choose **New inspection** → **Start simulator**. Loading takes one to two minutes; the first pass
starts by itself, the robot is sent when a defect is found, and the result appears on the Result page about three
minutes later.

## Commands

All from the repository root. Every script prints its options with `--help`.

```powershell
# Viewer
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live                 # live simulator, started from the viewer
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay <pass_id>     # a recorded pass, no Isaac Sim
#   --background <empty_pass>   accelerator for LiDAR segmentation   --profile / --no-profile   --port <n>

# Simulator without the viewer (GPU, minutes)
& "$env:ISAAC_SIM_DIR\python.bat" sim\capture.py --defect hot_bearing:1:left:40   # record one pass
& "$env:ISAAC_SIM_DIR\python.bat" sim\capture.py --empty                           # empty-track pass
& "$env:ISAAC_SIM_DIR\python.bat" sim\live.py                                      # live simulator only

# Offline fusion and evaluation of a recorded pass
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay <pass_id> --rate 0 --output-root wip/data/out
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py <pass_id> --output-root wip/data/out
```

| Tool | Purpose |
|---|---|
| `tools\run_fusion.py` | Fusion over a recorded pass; writes results, cart cloud and alert |
| `tools\pointcloud_view.py` | A self-contained HTML point cloud viewer of a pass, with truth hit classes |
| `tools\bench_fusion.py` | Time per fusion stage against the scan budget |
| `tools\profile_report.py` | Summary and comparison of profiler sessions; merged trace for Perfetto |
| `tools\sim_probe.py` | Short Isaac checks: `short-pass`, `mission-short`, `render-load`, `ptz-video` |
| `tools\compare_seats.py` | Decision seats on made-up inspections, no simulator |
| `tools\thermal_batch.py` | Record a batch of thermal fault passes for evaluation |
| `tools\export_layout.py`, `tools\waypoint_picker.html` | Pick robot waypoints and the dock on the measured floor plan |
| `tools\audit_scene.py`, `tools\validate_cart.py` | Check the built scene and the cart asset |
| `evaluation\*.py` | Metrics against truth: LiDAR (M1), colour, thermal, alerts, motion and timing robustness, ICP comparison |

## Configuration

Parameters live in `config/*.yaml`, one file per concern, read through one typed loader
(`portal_core.config.load_config`) that rejects unknown keys, wrong types and out-of-range values with the full key
path. Code holds no geometry, rates or thresholds; a replayed pass takes its calibration and device parameters
from its own manifest.

| File | Holds |
|---|---|
| `config/sensors/sensors.yaml` | The instrument list, frame conventions, mounting, the shared video preset |
| `config/sensors/{rgb,thermal,lidar,acoustic,ptz}.yaml` | One file per device type |
| `config/sensors/capture.yaml` | Pass plan, injected faults, timeline rate, LiDAR return processing, what is recorded |
| `config/sensors/temperatures.yaml`, `sounds.yaml` | Generation side only: part temperatures, sound sources (placeholders) |
| `config/scene/` | Measured gantry and track geometry, the lab room, prim paths |
| `config/subjects/` | The editable cart model and its validation |
| `config/fusion/fusion.yaml` | Fusion and alert rules; `evaluation.yaml`, `hit_classes.yaml` for evaluation |
| `config/platforms/robot.yaml` | Robot dock, waypoints and covers, mission tolerances, who decides |
| `config/inspection/inspection.yaml` | Inspection limits and timeouts, agent model |
| `config/ui/` | Viewer, gateway and presentation camera |
| `config/runtime.yaml` | Paths, ports, seed, profiling (schema defaults when empty) |

Precedence, lowest to highest: schema defaults, `config/*.yaml`, an overlay `config/env/<name>.yaml` selected by
`PORTAL_SIM_ENV` (`fast_smoke`, `robot`, or an unversioned `local_*`), `PORTAL_SIM_*` environment variables for
runtime keys (`PORTAL_SIM_RUNS_ROOT`, `PORTAL_SIM_OUTPUT_ROOT`, `PORTAL_SIM_GPU_DEVICE`, …), command-line options.

Recordings are inputs; derived results go to the output root. Both default to `runs/`; set `--output-root` or
`PORTAL_SIM_OUTPUT_ROOT` when recordings are shared.

## Data formats

```text
runs/pass_YYYYMMDD_HHMMSS/          one saved pass (saving is optional; ids are local timestamps)
  manifest.json                     devices, calibration, time base, configuration and its hashes, diagnostics
  lidar_left/  lidar_right/         one .npy per scan: x, y, z, intensity, ring, t; sensor frame; float64 time
  rgb_top/  rgb_left/  rgb_right/   lossless PNG frames and frames.json
  thermal_left/  thermal_right/     16-bit radiometric PNG, 0.01 K per count
  acoustic_left/  acoustic_right/   waveform.npy (channels × samples, Pa) and meta.json (rate, microphone positions, block times)
  robot/                            mission.json, photographs per waypoint (RGB and thermal), robot videos
  truth/                            cart trajectory, per-point hit labels, thermal instance masks, sound sources

runs/inspections/insp_YYYYMMDD_HHMMSS/
  report.json                       findings, gaps, rounds, missions and outcomes, conclusion, limits
  decisions.jsonl                   every view put to the seat and every answer, in order
  images/                           the robot's photographs when the pass itself was not saved
```

Alert (what fusion hands downstream; the full contract is in `portal_core/`):

```json
{"pass_id": "pass_20261218_143052", "timestamp": 7.7,
 "defects": [{"type": "bearing_overheat", "component": "bearing", "location": "axle_1_left",
              "confidence": 1.0, "evidence": ["thermal_left", "lidar_left"]}]}
```

Fusion and the backend read a pass only through `portal_core.runs.Run`, which exposes observations and an
allowlisted part of the manifest. `truth/` and the generation plan are for the simulator and `evaluation/` only;
tests enforce this.

## Tests

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                      # all, a few minutes
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .     # one directory
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest tests.unit.fusion.lidar.test_motion    # one module
```

1470 test cases (2026-12-23). No test starts Isaac Sim, opens a recorded pass or asserts a wall-clock time.

| Directory | Holds |
|---|---|
| `tests/unit/` | One module at a time, mirroring the source tree, on synthetic inputs |
| `tests/integration/` | Publisher to backend to event stream; a synthetic pass through fusion and evaluation |
| `tests/regression/` | New code against frozen copies of the code it replaced, bit for bit |
| `tests/architecture/` | Layer dependencies, no cycles, Isaac and truth isolation, one YAML reader, prim path convention, portable tracked files, test layout |
| `tests/fixtures/` | Synthetic data builders and fakes |

Code that only runs inside Isaac Sim (`sim/acquisition/`, `sim/liveview/`, most of `sim/scene_builder/`) is checked
by `tools\sim_probe.py` and by simulation runs, not by unit tests.

## Debugging

| Question | Where to look |
|---|---|
| Does fusion give the same numbers after a change? | Run `tools\run_fusion.py --replay PASS --rate 0` before and after and compare `results.json` and `cart_cloud.npy`; replay is deterministic apart from timing fields |
| What do the LiDARs see? | `tools\pointcloud_view.py PASS`; colour by "hit (truth)" shows which prim each ray hit |
| Which fusion stage is slow? | `tools\bench_fusion.py --replay PASS` |
| Where does the time of a live pass go? | The Performance page, or `tools\profile_report.py SESSION --pass PASS` and the merged trace in ui.perfetto.dev |
| Why is a stream stale or missing? | `GET /api/snapshot` (`health` per device); thresholds in `config/ui/viewer.yaml` |
| Why did the inspection decide this? | The Result page, or `runs/inspections/<id>/decisions.jsonl` |
| A configuration error at start | The message names the full key and the file |
| An architecture test fails | Its message names the file and the import or string that breaks the rule |

Intermediate files of an investigation go under `wip/` (ignored by git), never into `runs/`.

## Performance

Measured on one desktop (RTX 5080, 2026-12-23, one run each); not figures for the target embedded computer.

| | Value |
|---|---|
| Simulation speed during the pass | 0.23 × real time, 62 ms per update (median), 110 ms (95th percentile) |
| Simulation speed while the robot is out | 0.14 × real time, 110 ms per update (median) |
| Presentation view in the browser | about 14 frames per second during the pass, 8.5 during the mission |
| One live inspection with a robot mission, start to archived report | about 190 s wall |
| Fusion per LiDAR scan | 14 to 31 ms against the 100 ms scan period (replay) |

Most of each update is Isaac Sim's own rendering and physics (`app_update`).

## Limitations

- **Synthetic signals.** Thermal images and sound are synthesised from placeholder temperatures and levels, and the
  detection thresholds use the same placeholders. Results show that the pipeline is consistent, not that it works
  on real thermal images or real sound.
- **Re-inspection does not change a finding yet.** The robot's photographs are kept and listed, not analysed.
- **Sound** is free-field, direct path only, without reflections or shadowing; it can only be attributed to an axle
  end, not to the bearing or the wheel. The robot has no microphone and cannot repeat a sound measurement.
- **One cart type.** Part names come from a table of nominal positions (`fusion.thermal.nominal_parts`); a different
  cart needs a new table, and nothing warns when it is wrong.
- **Motion along the track only.** Lateral sway widens the fused cart; yaw degrades the speed estimate.
- **No clock correction.** Fusion does not estimate offsets or drift between instruments; in the simulator every
  device shares one clock. A thermal clock offset of 200 ms names the wrong part (replay test).
- **Losing a whole thermal camera** misses the overheat; the report then states that temperature is unknown.
- **Robot.** Waypoint coverage (`covers`) is computed for the parked cart and written by hand; the PTZ snaps between
  aims without a slew rate; the docking yaw error is about 18°.
- **The room mesh has no ceiling** (no LiDAR returns above +16° elevation), and the dock has no physical model.

## Roadmap

In order: read the temperature of the target part from the robot's thermal photograph; let re-inspection results
change the conclusion; severity and a coverage list per inspection; a different fault scenario per pass; Reset
comparison runs; re-record the thermal evaluation batch; continuous mode and an event entry; MVP acceptance.

Later: missing and deformed parts from the point cloud; RGB appearance checks of the robot's photographs;
recalibration with real recordings; pluggable geometry sensors (a depth camera instead of LiDAR, designed and
probed in simulation, parked); an A/B fusion workbench.

## Connecting real sensors

Fusion, evaluation, backend and frontend depend on two interfaces of `portal_core`, not on the simulator. A recorder
for the real rig provides one or both:

1. **Recorded passes**, written with `portal_core.runs.RunWriter`: LiDAR scans as `LIDAR_DTYPE` arrays in the sensor
   frame with per-point times, frames with their entries, and a manifest with streams, devices, calibration
   (sensor-to-portal per LiDAR; intrinsics, distortion and pose per camera) and time base.
2. **The live channel**, published with `portal_core.live.LivePublisher`, answering the commands of
   `portal_core/live/control.py`. The backend then shows the rig exactly as it shows the simulator.

The real rig must supply what the simulator has for free: a common clock for all instruments, extrinsic calibration
to the portal frame, lens distortion (OpenCV pinhole, k1 k2 p1 p2 k3), an empty-track recording for the background
model, and reference measurements instead of truth for evaluation.

## Conventions

- **One frame.** World equals portal: origin where the gantry section meets the track centreline, z = 0 at the rail
  top, +X along the track, +Y left, +Z up, metres. The cart travels along −X. The cart frame is the portal frame
  shifted along X by the estimated displacement.
- **One time base.** float64 seconds from the start of the pass for every stream and every LiDAR point, on the
  physics clock. Never float32.
- **Single pass.** One pass is one Isaac Sim process, one stage, one continuous timeline; streams are never recorded
  separately and combined.
- **Instrument ids** come from `config/sensors/sensors.yaml`; code never lists them.
- **Truth is separate** and only `evaluation/` reads it.
- **No numbers in code**; everything measurable is in `config/` or in a recording's manifest.
- **Loopback only.** Every server binds to 127.0.0.1.

Coding agents working on this repository follow [AGENTS.md](AGENTS.md).
