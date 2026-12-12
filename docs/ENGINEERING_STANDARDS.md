# Rail Cart Inspection Portal | Engineering Standards and Agent Roles

Shared engineering standards for all coding agents (Claude Code, Codex, Antigravity/Gemini, and any other agent or human contributor) working on `portal_sim`.

Use this document together with [AGENTS.md](../AGENTS.md) (workflow and routing), [PROJECT_SPEC.md](PROJECT_SPEC.md) (scope, measured geometry, hardware decisions), [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md) (layout, layers, stage order), [SENSOR_FUSION.md](SENSOR_FUSION.md) (architecture, contracts, acceptance), and [FUSION_STATE.md](FUSION_STATE.md) (verified evidence, gaps, next checkpoint).

---

## 1. Non-negotiable project invariants

Every change must preserve the confirmed architecture recorded in [PROJECT_SPEC.md](PROJECT_SPEC.md):

- **V4 Single Pass:** one traversal, one Isaac Sim process, one USD Stage, one continuous float64 simulation timeline per pass. Never re-run the cart, switch scenes per frame, or splice separate passes to fill missing channels.
- **Scene composition:** cleaned stationary 3DGS lab background (`assets/lab/projectroom_gs_cleaned.usdc` / `projectroom_gs_cart_removed.usdc`), LiDAR-only room proxy re-cast (LiDAR does not use 3DGS returns), one frozen editable mesh cart (`assets/cart/rail_cart.usd` referenced under `/World/Cart/test`; structural defects via per-run USD overrides, never by mutating the frozen asset).
- **Instruments:** seven configured instruments (`portal/rgb_top`, `portal/lidar_left`, `portal/lidar_right`, `portal/thermal_left`, `portal/thermal_right`, `portal/acoustic_left`, `portal/acoustic_right`). The presentation camera is separate and never counts as an instrument.
- **Read-only source data:** `assets/source/` is original scan data and must never be modified.
- **Coordinate and time base:** world equals portal (`+X` along track, `+Y` left, `-Y` right, `+Z` up, `z = 0` at rail top, meters). Normalized acquisition timestamps (pass-relative stream and per-point times) use `float64` simulation seconds relative to pass origin and must never be downcast to `float32`; raw device clocks (e.g., integer nanosecond `ts_ns`, `frame_start_ns`, `frame_end_ns`, and raw clock origins) and wall-clock UTC metadata are preserved alongside them per [SENSOR_FUSION.md §4](SENSOR_FUSION.md#4-recording-and-timing).

---

## 2. Zero inappropriate hardcoding

Code must be configuration-driven and discover hardware/scene properties from configuration or run metadata.

### Must come from `config/` (or the run `manifest.json` when reprocessing)

- **Geometry and poses:** lab registration, rail/portal/cart dimensions, mounting positions and orientations, bracket offsets, clearance envelopes, swept-envelope tolerances.
- **Sensors and signals:** sensor IDs, sensor counts, device models, hardware revisions, ring/channel subsets, scan rates / FPS, resolutions, FOVs, min/max ranges, noise curves, temperature tables, acoustic array geometry.
- **Algorithms and rules:** voxel sizes, corridor bounds, registration steps, association tolerances, defect thresholds, confidence/score parameters, display colour scales.
- **Execution and infrastructure:** pass speeds, travel ranges, warm-up/tail durations, random seeds, defect-injection schedules, presentation presets, hosts, ports, filesystem paths, compute/device targets.

UI, gateway, fusion, and evaluation logic must discover sensors and presets from config or run metadata — never hardcode `"7"`, literal sensor ID lists (e.g., `["lidar_left", "lidar_right"]`), or device-specific constants inside logic.

When adding or changing a parameter in `config/*.yaml`, include a concise YAML comment stating its source (lab measurement, hardware datasheet, user decision, or provisional placeholder) and ensure it is covered by manifest config hashing.

### Allowed in code

- Mathematical and physical constants (e.g., `math.pi`, documented physical constants).
- Unit conversions (e.g., degrees/radians, meters/millimeters, seconds/nanoseconds).
- File-format and schema key names, structured array `dtype` definitions (e.g., `LIDAR_DTYPE`), contract enum values, and allowlist key sets (e.g., `OBSERVATION_MANIFEST_KEYS`).
- Deterministic test inputs, fixtures, and numerical tolerances inside `tests/`.

When in doubt, place the value in `config/` with a source comment.

---

## 3. Configuration management

> **Status note:** *Loader API details finalised after P1.* The rules below define the target contract enforced starting in refactoring phase P1; verify the exact Python module/function signatures against the codebase once P1 lands.

- **Single typed loader:** all runtime configuration must be loaded through one typed, validated configuration loader. Ad-hoc `yaml.safe_load()` + raw dict indexing in application modules outside the loader is prohibited.
- **Fail-fast validation:**
  - Reject unknown or misspelled keys strictly (no silent ignoring).
  - Reject missing required keys, wrong types, and out-of-range values at load time.
  - **No silent fallbacks:** do not use `.get("key", magic_default)` or `try/except` defaults to mask missing or malformed configuration.
  - **Full key path in errors:** every validation error must include the full dotted key path (e.g., `sensors.lidar.min_range_m`) and the source file or environment variable name.
- **Configuration precedence** (lowest to highest):
  1. Schema defaults (declared explicitly on typed schema fields only where a genuine default is valid).
  2. Base files under `config/*.yaml` (one file per concern).
  3. Environment overlay `config/env/<name>.yaml`, activated via `PORTAL_SIM_ENV=<name>` (carries machine-specific runtime keys such as local roots and endpoints).
  4. `PORTAL_SIM_*` environment variables — **runtime keys only** (machine-specific paths, host/port bindings, log level, runtime switches). Environment variables must not silently override measured rig geometry or hardware calibration.
  5. Explicit CLI arguments for the current invocation.
- **Reprocessing and replay:** when replaying or reprocessing a recorded run, calibration, mounting poses, and device profiles must be read from that run's `manifest.json` (via the observation allowlist), not from the working tree's current `config/*.yaml`. Record config hashes in every run manifest.
- **Machine-specific locations:** machine-specific runtime paths — **runs root**, **output root**, **asset root**, and **source root** — are runtime keys supplied via either `config/env/<name>.yaml` (selected by `PORTAL_SIM_ENV`) or `PORTAL_SIM_*` environment variables (following the precedence above); **both sources must pass through the typed config loader's validation**. `ISAAC_SIM_DIR` is **only** the shell/PowerShell entry-point variable used to launch Isaac Sim's Python (`& "$env:ISAAC_SIM_DIR\python.bat" ...`), not a bypass around loader validation for application paths. Never embed machine-specific absolute paths (such as `E:\work\portal_sim`, `E:\App\isaacsim`, or user-home paths) in code. Always use `pathlib.Path` without hardcoded path separators.
- **Output isolation:** treat shared recorded `runs/` directories (once capture closes a pass) as **read-only inputs**, alongside read-only `assets/source/`. Never write derived outputs, logs, caches, or test artifacts into shared recorded runs. All derived outputs — `evaluation_m1` reports, fusion replay results, background caches, and experiment results — must be written under a **separate configured output root**. *(P1 migration in progress / P1 迁移中: pre-P1 baseline behavior — such as `evaluation/m1_lidar.py` writing to `<run>/evaluation_m1/`, fusion replay/cache files written under run directories, and `SENSOR_FUSION.md` §9 derived paths under `runs/pass_XXXX/` — is being migrated to the independent output root in P1 and must not be documented as compliant or completed.)*

---

## 4. Layer and dependency rules

Follow the canonical layer dependency graph in [PROJECT_STRUCTURE.md §1](PROJECT_STRUCTURE.md#1-layers-and-dependency-rules) (`config/` feeds all layers; `sim/` and `synth/` write `runs/`; `portal_core/` reads `runs/` and feeds `fusion/`, `evaluation/`, and `gateway/`; `fusion/` feeds `evaluation/` and `gateway/`; `sim/` connects to `gateway/` only for live previews/controls; `gateway/` serves `viewer/` — `evaluation/` does not feed `gateway/` in the §1 graph).

| Boundary | Rule |
|---|---|
| **Isaac Sim runtime** | Only `sim/` and `tools/` may import `isaacsim` or `omni` or start a `SimulationApp`. |
| **USD (`pxr`)** | `pxr` is permitted only in `sim/`, `tools/`, and dedicated USD asset utilities — never in `fusion/`, `evaluation/`, `gateway/`, `viewer/`, or non-USD `portal_core` readers. |
| **Isaac-free replay** | `portal_core/`, `fusion/`, `evaluation/`, `gateway/`, `viewer/`, and `synth/` must run on recorded `runs/` without Isaac Sim installed. |
| **Generation-only data & truth writing** | `portal_core/writer.py` is the **sole truth writer** (write-only, invoked by `sim/`; never reads truth). `synth/` (planned M3) reads **generation-only** intermediate artifacts (masks, source trajectories) to synthesize thermal/acoustic observations and must never leak truth or labels into observation manifests. |
| **Truth isolation (inference & serving)** | `fusion/` and `gateway/` read observations **exclusively** through `portal_core` observation readers (`run_io.py`, enforcing the `OBSERVATION_MANIFEST_KEYS` manifest allowlist). `portal_core` observation readers, `fusion/`, `gateway/`, and `viewer/` never open `labels.json`, `truth/`, semantic IDs, ideal moving-part poses, injected clock errors, or defect parameters. |
| **Truth consumption & diagnostic exception** | `evaluation/` is the **sole production consumer** of evaluation truth (`truth/`, `labels.json`). Outside `evaluation/`, reading `truth/` is allowed **only** for explicitly allowlisted offline diagnostic tools — currently `tools/pointcloud_view.py` (for explicitly labelled hit-class diagnostic colouring only; never feeding fusion or gateway). Any new diagnostic tool requesting truth access requires explicit allowlist registration in the boundary test and explicit truth labelling in its output. |
| **Viewer and network** | `viewer/` communicates **only** with `gateway/` over localhost HTTP/event streams. Every local server (`gateway/`, `portal_core/live.py`, Isaac `python_server`) binds to `127.0.0.1` only (never `0.0.0.0`). Never expose or proxy Isaac Sim's `python_server` (`127.0.0.1:8226`) to the browser. No external CDN dependencies in `viewer/` unless explicitly approved. |
| **USD prim paths** | Centralize `/World/...` prim path conventions in one dedicated path-convention module (and config) rather than scattering literal prim paths across scripts. |
| **Side-effect-free imports** | Importing any module must have no side effects: no `SimulationApp` startup, no socket binds, no file writes, no global USD/stage mutation. *(Known pre-refactor violation: importing `sim/scene.py` starts Isaac Sim — audit A1, targeted for P2.)* |
| **Acyclic module graph** | The internal module dependency graph must remain strictly acyclic (no circular imports). Shared contracts belong in `portal_core/`. |

---

## 5. Errors, logging, and text I/O

- **Explicit exceptions instead of `assert`:** never use `assert` for runtime validation, config checks, I/O verification, or contract enforcement (`python -O` strips `assert` statements, and `AssertionError` hides failure causes). Raise explicit exceptions (`ValueError`, `KeyError`, `FileNotFoundError`, `RuntimeError`, or dedicated schema/validation exceptions) with concrete context (key path, file path, `run_id`, actual vs. expected value). Reserve `assert` for test code or unreachable internal invariants.
- **Standard-library `logging` instead of `print`:** library and pipeline modules must use Python's `logging` module (`logger = logging.getLogger(__name__)`) rather than `print()`. Include `run_id` / `pass_id` context in log records (via `LoggerAdapter`, `extra`, or structured formatter) whenever operating on a run. CLI entry points may write structured summaries or requested outputs to `stdout`, while progress, warnings, and errors go through `logging`.
- **UTF-8 for all text I/O:** pass `encoding="utf-8"` explicitly on every text file open/read/write (`open(..., encoding="utf-8")`, `Path.read_text(encoding="utf-8")`, `Path.write_text(..., encoding="utf-8")`) so Windows system codepages never corrupt YAML, JSON, CSV, or Markdown. Normalize line endings intentionally when hashing text files.
- **Timestamp precision:** store and process **normalized acquisition timestamps** (pass-relative stream and per-point times) as `float64` simulation seconds, preserving per-point times in structured arrays rather than homogeneous `float32` point matrices. Retain raw device clock fields (e.g., integer nanosecond `ts_ns`, `frame_start_ns`, `frame_end_ns`, clock origins) and wall-clock UTC creation timestamps in their native formats alongside normalized acquisition times per [SENSOR_FUSION.md §4](SENSOR_FUSION.md#4-recording-and-timing).

---

## 6. Testing and verification

- **Single standard test command** (PowerShell, from repository root):
  ```powershell
  & "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests
  ```
  *(Isaac Sim's bundled Python supplies `numpy` and `unittest`; `pytest` is not installed.)*
- **Cadence:** run the full non-Isaac test suite after every refactoring step or code change, and report exact pass/fail counts.
- **Pure-function testability:** keep geometric, mathematical, time-alignment, config-validation, and data-contract logic in pure, Isaac-free functions covered by unit tests.
- **Regression replay vs. golden:**
  - `tests/test_m1_regression.py` programmatically verifies fusion replay against the golden regression fixture `tests/fixtures/m1_small/expected.json` (float tolerance `1e-9`) whenever the local P0 safety net is present. `tests/baselines/metrics_pre_refactor.json` is a **manual reference summary** of pre-refactor full-pass M1 and cart-validation metrics for human/reviewer comparison (not programmatically asserted by `tests/test_m1_regression.py`).
  - **Never re-record goldens without an explicit, intended, documented behavior change.** This rule governs **both** golden-writing paths: `tests/test_m1_regression.py --record` (overwrites `tests/fixtures/m1_small/expected.json`) and running `tools/scene_snapshot.py` **without `--check`** (its default mode overwrites `tests/baselines/scene_snapshot.json`). Re-recording a golden to silence a regression is forbidden.
  - *(Note: per the 2026-12-12 user decision, the P0 safety-net files are currently local-only via `.git/info/exclude`; see [PROJECT_STRUCTURE.md §5](PROJECT_STRUCTURE.md#5-version-control).)*
- **Isaac-dependent checks:** scene builds (`sim/scene.py`), scene snapshot checks (`& "$env:ISAAC_SIM_DIR\python.bat" tools\scene_snapshot.py --check`), capture runs, and GPU benchmarks require Isaac Sim and must **only** be run with **explicit user approval** (never self-approved by an agent or sub-task). Never launch Isaac Sim during documentation-only, review, or non-Isaac tasks; instead, list Isaac checks explicitly as unverified. Note that `tools/scene_snapshot.py --check` reads `assets/portal_scene.usd` from disk: after any change to scene-generation code or scene config, rebuild the scene first (`& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py --no-preview`, only with explicit user approval) before running `--check`, or `--check` will compare only the stale on-disk USD.

---

## 7. Automated checks list

These checks define the enforceable quality gate (combining active baseline checks in `tests/test_m1_lidar.py` and planned extensions in `tests/test_boundaries.py` across P1–P2; status is recorded explicitly so planned checks are not misrepresented as active):

| Check | What it verifies | Target enforcement | Current status (2026-12-12) |
|---|---|---|---|
| **Boundary imports** | Matches §4 exactly: `isaacsim`/`omni` only in `sim/`, `tools/`; `pxr` only in `sim/`, `tools/`, asset utilities; `portal_core/writer.py` is **write-only** for truth (the sole truth writer, never a truth reader); generation-only data only in `sim/`, `synth/`; reading `truth/` or `labels.json` is permitted **only** in `evaluation/` plus explicitly allowlisted offline diagnostic tools (currently `tools/pointcloud_view.py` only) — no truth reads anywhere in `portal_core/` (including `writer.py`), `fusion/`, `gateway/`, or `viewer/` | `tests/test_m1_lidar.py::Boundaries` (baseline) → expanded in `tests/test_boundaries.py` (full AST scan) | **Partial (baseline active)** — `tests/test_m1_lidar.py::Boundaries` already AST-scans `portal_core/`, `fusion/`, `evaluation/` for `isaacsim`/`omni`/`pxr`/`carb` imports and blocks `truth/`, `labels.json`, `'truth'` string literals in `portal_core/` (currently skipping `writer.py` because it writes truth paths) and `fusion/`; `tests/test_boundaries.py` will expand to full repo coverage, `tools/` allowlist enforcement, and verifying `writer.py` stays write-only for truth |
| **Single YAML loader** | No `yaml.safe_load` or `yaml.load` calls outside the typed config loader module | `tests/test_boundaries.py` (AST scan) | Planned (after P1) |
| **Centralized USD paths** | No `"/World/..."` / `'/World/...'` literals outside the path-convention module (and config/tests) | `tests/test_boundaries.py` (AST scan) | Planned (after P2) |
| **Bidirectional schema keys** | Every key in `config/*.yaml` (and `config/env/*.yaml`) is declared in the typed schema (no unknown/dead keys), and every declared schema key is consumed by production code **or** explicitly registered in a schema `reserved_keys` list (for planned/provisional keys); mere mention in documentation does **not** satisfy key usage | Config schema test in `tests/` | Planned (after P1) |
| **Side-effect-free imports** | Importing non-entrypoint modules does not launch `SimulationApp`, open sockets, or write files | Subprocess import check in `tests/` | Planned (after P2; `sim/scene.py` violates today — audit A1) |
| **Acyclic module graph** | Internal import graph across packages/modules has zero cycles and obeys the canonical §1 layer DAG | `tests/test_boundaries.py` (AST graph check) | Planned |
| **Replay equals baseline** | `tests/test_m1_regression.py` replay matches `tests/fixtures/m1_small/expected.json` (`1e-9` float tolerance; `metrics_pre_refactor.json` is manual reference only); with explicit user approval (and after rebuilding `assets/portal_scene.usd` if scene code/config changed), `tools/scene_snapshot.py --check` matches `tests/baselines/scene_snapshot.json` identically (never omit `--check` unless re-recording an intended documented change) | `tests/test_m1_regression.py` + `tools/scene_snapshot.py --check` | Active (local P0 safety net) |

---

## 8. Workflow and evidence discipline

- **Git and workspace safety:** do not commit, push, merge, stash, reset, or publish unless explicitly requested by the user. Preserve unrelated working-tree changes. Never edit `assets/source/`.
- **Evidence truthfulness:** explicitly distinguish **synthetic fixtures**, **replay**, **simulation**, and **hardware** evidence. A plan, preview image, or prior model's summary is never proof that a feature works. For visual changes, inspect actual renders. Report unavailable or unrun checks explicitly as unverified.
- **No silent mutations of record:** never silently change measured geometry/values, promote planned items to completed work, or unilaterally resolve recorded conflicts. Record unresolved conflicts explicitly and escalate to the user.
- **Handoff in `docs/FUSION_STATE.md`:**
  - Recheck the current `docs/FUSION_STATE.md` before editing and preserve all newer entries.
  - Record date, scope/branch, changed paths, rationale, exact commands run, observed outcomes and numbers, artifact locations, limitations/unverified items, and one concrete next step.
  - When multiple workers run concurrently, only the assigned owner edits `docs/FUSION_STATE.md`; other workers return their handoff text in their report to avoid concurrent-edit conflicts.

---

## 9. Engineering roles (harness-neutral)

These eight roles apply regardless of agent runtime or model provider (Claude Code, Codex, Antigravity/Gemini, etc.). They supersede harness-specific local role files (such as `.claude/agents/*.md`) as the shared team reference.

> **Cross-provider independence rule:** The **Implementer** and the **Independent Reviewer** for any change **must be from different model providers** to prevent correlated blind spots and self-approval bias.

### Role summary matrix

| Role | Primary responsibility | Owned paths | Key boundaries |
|---|---|---|---|
| **Team Lead** | Task decomposition, milestone/phase sequencing, worker coordination, conflict escalation, final handoff integration | `docs/FUSION_STATE.md` (single writer or delegates explicitly) | Verifies explicit **user** authorization and task scope before scheduling any Isaac Sim / GPU run (only the user grants Isaac/GPU approval); does not waive architectural rules or skip independent review |
| **Software Architect** | System shape, layer/dependency rules, data/API contracts, config schema, zero-hardcoding policy, refactoring plans, design reviews | `docs/SENSOR_FUSION.md`, `docs/PROJECT_STRUCTURE.md`, `docs/ENGINEERING_STANDARDS.md` | Proposes (does not unilaterally change) `docs/PROJECT_SPEC.md` and `AGENTS.md` unless explicitly assigned; does not write application code; does not launch Isaac Sim |
| **Simulation Engineer** | Isaac Sim 6.2 stage, 3DGS editing, frozen cart rebuilds, LiDAR room proxy & raycast, Single Pass capture, offline signal synthesis, Isaac-side tools, simulation performance | `sim/` (`presentation.py` shared with Frontend), `synth/`, Isaac-side `tools/` (`audit_scene.py`, `check_lidar_background.py`, `open_scene.py`, `validate_cart.py`, `scene_snapshot.py`), sim configs (`config/portal.yaml`, `sensors.yaml`, `cart_model.yaml`, `cart_validation.yaml`, `lab_room.yaml`, `capture.yaml`, `temperatures.yaml`, and `rendering.yaml` while present), generated `assets/` | Must follow 6.2 APIs (`isaacsim.sensors.experimental.rtx`); never modifies `assets/source/`; rebuilds frozen cart only via `--rebuild-cart` when requested; does not edit `portal_core/`, `fusion/`, `evaluation/`, `gateway/`, `viewer/` |
| **Sensor and Fusion Engineer** | Calibration & frame alignment, dual-LiDAR merge, background subtraction, motion estimation/compensation, RGB/thermal projection, acoustic beamforming, component association, defect decision rules, Alert JSON, evaluation metrics | `fusion/`, `evaluation/`, `portal_core/lidar.py` (and calibration/signal helpers), `tools/run_fusion.py`, `config/fusion.yaml`, algorithm specs under `experiments/` | Must run without Isaac Sim; no `isaacsim`/`omni`/`pxr` imports; `fusion/` never reads truth; `evaluation/` is the sole production truth consumer (bounded offline diagnostic exception in §4); meets real-time option A budget (each scan within one scan period) |
| **Backend Engineer** | Typed config loader, run layout & manifest contracts, allowlisted readers & sole truth writer, live channel, local HTTP/event gateway, simulation control routing, A/B job orchestration & caching | `portal_core/` (`run_io.py`, `writer.py`, `live.py`, config loader, time/manifest modules), `gateway/`, `experiments/` execution plumbing | Must run without Isaac Sim; no `isaacsim`/`omni`/`pxr` imports; binds all servers to `127.0.0.1` only; never routes to `127.0.0.1:8226`; enforces `OBSERVATION_MANIFEST_KEYS` allowlist; additive format evolution keeping existing runs readable; does not edit `sim/`, `synth/`, `viewer/` |
| **Frontend Engineer** | Web Viewer & Fusion Lab (all eight workspaces), shared header/timeline/cursor UX, presentation presets & UX, point-cloud HTML viewer | `viewer/`, `config/presentation.yaml`, `sim/presentation.py` (jointly with Simulation Engineer: UX/presets vs. render cost/stage integration), `tools/pointcloud_view.py` | Talks only to `gateway/` on localhost; never connects to `127.0.0.1:8226`; offline-first (no unapproved external CDNs); dynamic device/preset discovery; enforces layer-vs-input A/B semantics and explicit synthetic/unavailable/Live-vs-Replay states; does not edit `portal_core/`, `fusion/`, `evaluation/`, `gateway/`, or `sim/` beyond `sim/presentation.py` |
| **Test Engineer** | Test strategy, unit/integration/regression tests, automated boundary/static checks, synthetic fixtures, baseline integrity | `tests/` (and test helper modules/fixtures) | Maintains non-Isaac test suite and `tests/test_boundaries.py`; ensures neither regression goldens (`--record`) nor scene snapshots (`scene_snapshot.py` without `--check`) are re-recorded without an intended documented change; reports production defects to the owning engineer rather than silently patching production code; runs Isaac-dependent checks only with explicit **user** approval |
| **Independent Reviewer** | Read-only verification of correctness, test outcomes, regression deltas, boundary compliance, hardcoding, invariants, performance budgets, and doc/state accuracy | **Read-only** (no file edits) | **Must run on a different model provider than the implementer.** Never modifies files or fixes findings directly; never launches Isaac Sim unless explicitly approved by the **user**; outputs ranked findings (`blocker` / `important` / `nit` / `pre-existing`) with `file:line`, failure scenario, rule violated, owning role, test results, and unverified checks |

### Cross-role coordination rules

- **Schema and contract changes:** changes to config schemas, manifest fields, `viewer/index.json`, gateway endpoints, or Alert JSON are designed/arbitrated by the **Software Architect** and documented in [SENSOR_FUSION.md](SENSOR_FUSION.md) before implementation.
- **Shared files:** `sim/presentation.py` is shared between Simulation Engineer (stage integration, render cost) and Frontend Engineer (preset definitions, camera UX). `portal_core/` contracts between Sensor/Fusion and Backend are coordinated via explicit module ownership and Architect sign-off.
- **Concurrent work:** each worker edits only its assigned files/branch, never commits or merges unilaterally, and reports needed edits to out-of-scope documents (such as `docs/FUSION_STATE.md`) back to the **Team Lead**.
