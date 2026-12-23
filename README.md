# Rail Cart Inspection Portal

A simulation of a trackside inspection portal for rail carts, with the multi-sensor fusion pipeline, the
re-inspection workflow and the web viewer that will later run on the real rig. A cart passes once through an arch
that carries nine instruments (2 LiDAR, 3 RGB cameras, 2 thermal cameras, 2 passive acoustic cameras). The pass is
rendered in NVIDIA Isaac Sim 6.3, fused into a coloured, temperature-mapped 3D model of the cart, and checked for
overheated bearings and wheels and for abnormal sound at each axle end. When something is found, a decision seat
(a fixed rule by default, or a language-model agent) may send a quadruped robot to fixed points to photograph the
parked cart in RGB and thermal. Every pass ends in an archived inspection report, and everything can be watched
live or replayed in a browser.

The simulator is the only part that needs Isaac Sim. Recording format, fusion, evaluation, backend and frontend
run without it, on recorded passes, and are written so that a recorder for the real sensors can replace the
simulator.

**Status** (what is verified, with which evidence, and what is open): [docs/FUSION_STATE.md](docs/FUSION_STATE.md).
The robot's photographs are kept but not yet analysed, so a re-inspection does not change a finding. Temperatures
and sound levels are placeholders, and both thermal images and sound are synthetic. The system-level design the
code evolves toward is [docs/AMIP_System_Design_v1.md](docs/AMIP_System_Design_v1.md).

## How it fits together

```mermaid
flowchart LR
    CFG[config/*.yaml] -.-> SIM & FUS & BE
    SIM[sim/<br/>Isaac Sim: scene, one pass] -->|runs/pass_XXXX/| REC[(recorded pass)]
    SIM -. live channel .-> BE
    REC --> FUS[fusion/<br/>LiDAR geometry and motion,<br/>RGB colour, thermal, sound, alerts]
    REC --> EVAL[evaluation/<br/>metrics against truth]
    FUS --> EVAL
    FUS --> BE[backend/<br/>HTTP + server-sent events]
    BE --> ORC[orchestration/<br/>one inspection per pass]
    ORC <-->|view / decision| DEC[decision/<br/>rule, agent, operator]
    ORC -->|mission| SIM
    ORC --> RPT[(runs/inspections/)]
    BE --> FE[frontend/<br/>browser]
    CORE[portal_core/<br/>contracts shared by all] --- SIM & FUS & EVAL & BE
```

| Directory | What it holds |
|---|---|
| `config/` | Every parameter: measured geometry, sensors, pass plan, fusion and evaluation settings |
| `sim/` | Isaac Sim side: `scene.py` builds the stage, `capture.py` records one pass, `live.py` runs passes and robot missions on command |
| `synth/` | Signal synthesis on the generation side: thermal images from part temperatures, microphone signals from moving sound sources |
| `portal_core/` | Contracts shared by every layer: typed configuration, run layout, sensor data formats, camera model, live channel, profiler |
| `fusion/` | Inference from observations only: LiDAR segmentation, motion, accumulation; RGB colouring; thermal mapping and hotspots; beamforming per axle end; alerts |
| `orchestration/` | The inspection of one pass as a deterministic state machine: what the decision seat may see, every check on a robot request, budgets, the report |
| `decision/` | The decision seat and its occupants: the rule (default), a language-model agent with the rule as fallback, the operator, off |
| `evaluation/` | Metrics against truth. The only code that reads truth |
| `backend/` | Local web backend (`python -m backend`): relays a live simulator or a recorded pass to the browser |
| `frontend/` | Static web frontend (no build step) |
| `tools/` | Operator and diagnostic scripts |
| `tests/` | Unit, integration, regression and architecture tests; none needs Isaac Sim |
| `assets/`, `experiments/`, `docs/` | Scene and cart assets, experiment plans, documents |

Details: [docs/PROJECT_STRUCTURE.md](docs/PROJECT_STRUCTURE.md) (layout and dependency rules) and
[docs/DEVELOPER_GUIDE.md](docs/DEVELOPER_GUIDE.md) (how it works, where to start reading, how to extend it).

## Requirements

- Windows with PowerShell. Paths and commands below are written for it.
- NVIDIA Isaac Sim 6.3 with an RTX GPU, and the environment variable `ISAAC_SIM_DIR` pointing to its directory.
  Every command uses the Python bundled with Isaac Sim (`python.bat`, Python 3.12), which already has the
  packages the project needs (numpy, scipy, Pillow, OpenCV, PyYAML). There is nothing to install with pip;
  videos are recorded with the H.264 encoder that is part of Windows.
- Node.js (optional): the tests of the frontend logic run under Node and are skipped without it.
- NVIDIA Warp (optional): GPU kernels of the fusion pipeline; the default is NumPy on the CPU.
- **Git LFS**, for the large assets the repository cannot regenerate. Run `git lfs install` once, then
  `git lfs pull` in a fresh clone; without it the scan and room meshes arrive as text pointers and the
  scene cannot be built.

What a clone does and does not get:

| | Where it comes from |
|---|---|
| The lab scan and the room collision meshes modelled from it | **Git LFS** (~270 MB). Captured once or made by hand, so nothing here can regenerate them. The Blender project itself is not tracked, because nothing reads it. |
| The three derived splats (`assets/environments/projectroom_gs_*.usdc`, 474 MB) | **Re-derived on the first scene build** by `ensure_derived()`, from the selection parameters and source sha256 in each `assets/environments/projectroom/derived/*.json` sidecar |
| Recorded passes (`runs/`) | **Not in the repository.** Record one with the simulator, or copy one in; replay needs at least one |

The tests run without any of it.

## Running it

All commands are run from the repository root.

```powershell
# 1. Tests (about two minutes; no Isaac Sim is started)
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests

# 2. Viewer on the live simulator (saving a pass to disk is optional, off by default). Open http://127.0.0.1:8780/
#    and start the simulator from New inspection; the pass, the robot and the report then run in the page.
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live

# 3. Viewer on a recorded pass (no Isaac Sim)
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay <pass_id>

# 4. Fusion and evaluation of a recorded pass, offline
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay <pass_id> --rate 0 --output-root wip/data/out
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py <pass_id> --output-root wip/data/out
```

Commands that start Isaac Sim (they need the GPU and take minutes):

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py                       # build assets/portal_scene.usd
& "$env:ISAAC_SIM_DIR\python.bat" sim\capture.py --empty             # record an empty-track pass (fusion background)
& "$env:ISAAC_SIM_DIR\python.bat" sim\capture.py --defect hot_bearing:1:left:40   # record a pass with a hot bearing
& "$env:ISAAC_SIM_DIR\python.bat" sim\live.py                        # live simulator, controlled from the viewer
```

The viewer (English) has eight pages: New inspection, the three steps of the current inspection (Pass,
Re-inspection, Result), and Fusion, Sensors, History and Performance. Archived inspections can be reopened from
History, and recorded passes replayed with a time bar.

**Who decides on re-inspection** is `robot.mission.trigger` in `config/platforms/robot.yaml`: `on_alert` (the
rule: send the robot to every point when the gantry reports a defect; the default), `agent` (a language model reads
the inspection's view and answers; failures, timeouts and refused requests fall back to the rule), `manual` (the
operator's button) or `off`. The agent runs through the local `claude` command line on this machine's own login,
without tools or repository access; the view's text leaves the machine. To try it on one machine only, put the
setting in an unversioned overlay such as `config/env/local_agent.yaml` and select it with
`PORTAL_SIM_ENV=local_agent`. `tools\compare_seats.py` plays made-up inspections through the real orchestrator to
compare seats without the simulator (`--claude-cli <model>` to include the agent).

Every script prints its options with `--help`. `--background <empty_pass>` is optional (an accelerator for
LiDAR object segmentation). Saving a live pass is also optional (off by default); saved passes are named by
timestamp (`runs/pass_YYYYMMDD_HHMMSS`).

## Configuration

Parameters live in `config/*.yaml`, one file per concern, and are read through one typed loader
(`portal_core.config.load_config`) that rejects unknown keys, wrong types and out-of-range values with the full
key path. Code holds no geometry, rates or thresholds.

Precedence, lowest to highest: schema defaults, `config/*.yaml`, an overlay `config/env/<name>.yaml` selected by
`PORTAL_SIM_ENV`, `PORTAL_SIM_*` environment variables (runtime keys only, for example `PORTAL_SIM_RUNS_ROOT`,
`PORTAL_SIM_OUTPUT_ROOT`, `PORTAL_SIM_GPU_DEVICE`), command-line options.

Recorded passes are inputs: derived results (fusion output, reports) go to the output root. By default both roots
are `runs/`; pass `--output-root` or set `PORTAL_SIM_OUTPUT_ROOT` when the recordings are shared.

## Recorded pass

```text
runs/pass_YYYYMMDD_HHMMSS/
  manifest.json                     devices, calibration, time base, configuration and its hashes
  lidar_left/  lidar_right/         one .npy per scan (x, y, z, intensity, ring, t), sensor frame, float64 time
  rgb_top/  rgb_left/  rgb_right/   lossless PNG frames
  thermal_left/  thermal_right/     16-bit radiometric PNG, 0.01 K per count
  acoustic_left/  acoustic_right/   waveform.npy (channels x samples, Pa) and meta.json (rate, microphone positions, block times)
  robot/                            mission record, photographs per point (RGB and thermal), robot videos
  truth/                            cart trajectory, per-point hit labels, thermal instance masks, sound sources

runs/inspections/insp_YYYYMMDD_HHMMSS/
  report.json                       findings, gaps, decision rounds, missions and outcomes, conclusion, limits
  decisions.jsonl                   every view put to the decision seat and every answer, in order
  images/                           the robot's photographs when the pass itself was not saved
```

An inspection report is written for every live pass, saved or not; it is a few kB.

Fusion and the backend read a pass only through `portal_core.runs.Run`, which exposes the observations and an
allowlisted part of the manifest. `truth/` and the generation plan are for the simulator and `evaluation/` only;
tests enforce this.

## Documents

| Document | Question it answers |
|---|---|
| [docs/AMIP_System_Design_v1.md](docs/AMIP_System_Design_v1.md) | What is the system, which modules does it have, how does an inspection run? (frozen design, Chinese) |
| [docs/DEVELOPER_GUIDE.md](docs/DEVELOPER_GUIDE.md) | How does the system work, where do I start reading, how do I debug and extend it? |
| [docs/PROJECT_STRUCTURE.md](docs/PROJECT_STRUCTURE.md) | Where does each piece of code live, and what may depend on what? |
| [docs/FILE_REFERENCE.md](docs/FILE_REFERENCE.md) | What is each file, and what are its entry points? (generated by `tools/file_reference.py`) |
| [docs/PROJECT_SPEC.md](docs/PROJECT_SPEC.md) | What is being built, with which measured data and constraints? (Chinese) |
| [docs/SENSOR_FUSION.md](docs/SENSOR_FUSION.md) | Design, interfaces, algorithms in detail, acceptance criteria |
| [docs/ENGINEERING_STANDARDS.md](docs/ENGINEERING_STANDARDS.md) | Rules for code, configuration and tests; the automated checks |
| [docs/FUSION_STATE.md](docs/FUSION_STATE.md) | What is verified today, what is blocked, what comes next (Chinese) |
| [docs/IMPLEMENTATION_PLAN.md](docs/IMPLEMENTATION_PLAN.md) | What is built next, in which order, and what proves each item done? (Chinese) |
| [docs/FUSION_LOG.md](docs/FUSION_LOG.md) | Dated session log (append only) |
| [AGENTS.md](AGENTS.md) | Workflow for coding agents |
