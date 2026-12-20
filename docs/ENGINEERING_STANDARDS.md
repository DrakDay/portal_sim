# Rail Cart Inspection Portal | Engineering standards

Rules for writing code, configuration and tests in `portal_sim`, for every contributor and coding agent. The
project invariants are in [PROJECT_SPEC.md](PROJECT_SPEC.md), the layer and dependency rules with their automated
checks in [PROJECT_STRUCTURE.md §1](PROJECT_STRUCTURE.md#1-layers-and-dependency-rules), the workflow in
[AGENTS.md](../AGENTS.md). This document does not repeat them.

## 1. Zero inappropriate hardcoding

Code is configuration-driven: it discovers hardware and scene properties from `config/`, or from a run's
`manifest.json` when reprocessing a recording.

**Must come from configuration**

- **Geometry and poses:** lab registration, rail/portal/cart dimensions, mounting positions and orientations,
  bracket offsets, clearance envelopes, swept-envelope tolerances.
- **Sensors and signals:** sensor IDs and counts, device models, hardware revisions, ring/channel subsets, rates,
  resolutions, FOVs, ranges, noise curves, temperature tables, acoustic array geometry.
- **Algorithms and rules:** voxel sizes, corridor bounds, registration steps, association tolerances, defect
  thresholds, score parameters, display colour scales.
- **Execution and infrastructure:** pass speeds, travel ranges, warm-up and tail durations, seeds, defect
  schedules, presentation presets, hosts, ports, paths, compute targets.

Never hardcode a sensor count, a literal sensor ID list (`["lidar_left", "lidar_right"]`) or a device constant
inside logic — the viewer, backend, fusion and evaluation all discover instruments from configuration or run
metadata. A modality's stream list is derived from what the configuration declares, never from a literal list of
file names.

**No cross-device or cross-modality leakage.** A device's settings are that device's. `resolve_video_config`
(`portal_core/config/video.py`) is the only way a stream's own encoding settings and the shared defaults are
combined, and it never accepts or falls back to another device's `StreamVideoConfig`: before 2026-12-20 the PTZ
head silently inherited the portal cameras' bitrate and the thermal head the RGB resolution. The same rule holds
for fusion: a modality stage reads its own layer, and the projection helpers are shared code rather than four
copies that drifted.

**Allowed in code:** mathematical and documented physical constants; unit conversions; file-format and schema key
names, `dtype` definitions (`LIDAR_DTYPE`), enum values and allowlist key sets (`OBSERVATION_MANIFEST_KEYS`);
deterministic inputs, fixtures and tolerances inside `tests/`.

When adding a parameter to `config/*.yaml`, give it a comment naming its source — lab measurement, hardware
datasheet, user decision, or provisional placeholder. When in doubt about a value, put it in `config/`.

## 2. Configuration

One typed loader: `portal_core/config/loader.py` `load_config`, schema in `portal_core/config/schema/` (one module
per YAML file), cross-file rules in `portal_core/config/validation.py`. `yaml.safe_load` plus raw dict indexing
anywhere else is prohibited (`tests/architecture/test_config_access.py`).

- **The directory is discovered, not listed** (2026-12-20). `discover()` walks `config/`; a file whose stem names
  a section is that section, and a file whose stem does not is a **part** of the sibling section named after its
  folder, when that section declares a field of that stem (`config/sensors/rgb.yaml` -> `sensors.rgb`). Adding a
  per-device file is therefore a schema edit and nothing else: never add a name to a map in the loader. A section
  name appearing in two folders is an error; a part may not duplicate a key of its parent; **every part is hashed
  into the manifest**, so splitting a file cannot quietly drop it out of a recording's provenance.

- **Fail fast.** Unknown or misspelled keys, missing required keys, wrong types and out-of-range values are
  rejected at load time, with the full dotted key path and the file or environment variable they came from. No
  `.get("key", magic_default)`, no `try/except` default that masks malformed configuration.
- **Precedence**, lowest to highest: schema defaults (only where a genuine default is valid) → `config/*.yaml` →
  the overlay `config/env/<name>.yaml` selected by `PORTAL_SIM_ENV` → `PORTAL_SIM_*` environment variables →
  explicit CLI arguments. Environment variables carry **runtime keys only** (machine-specific paths, host/port
  bindings, log level, switches); they never override measured rig geometry or calibration.
- **Reprocessing.** When replaying a recording, calibration, mounting poses and device profiles come from that
  run's `manifest.json` through the observation allowlist, not from the current working tree. Every manifest
  records the configuration hashes.
- **Machine-specific paths** — runs root, output root, asset root, source root — are runtime keys, supplied
  through `config/env/<name>.yaml` or `PORTAL_SIM_*`, and both go through the loader's validation. `ISAAC_SIM_DIR`
  is only the shell variable that launches Isaac Sim's Python, never a bypass for application paths. No absolute
  machine path in code (`E:\work\portal_sim`, `E:\App\isaacsim`, a home directory); always `pathlib.Path`, never a
  hardcoded separator.
- **Output isolation.** A recorded pass is a read-only input once capture closes it, like `assets/environments/projectroom/scan/`.
  Derived outputs — evaluation reports, fusion results, background caches, experiment results — go under the
  configured output root. `ResourceRoots` separates `runs_root` from `output_root`; both default to `runs/` in a
  plain checkout, so pass `--output-root` or `PORTAL_SIM_OUTPUT_ROOT` whenever the recordings are shared.

## 3. Errors, logging and text I/O

- **Explicit exceptions, not `assert`.** `python -O` strips `assert`, and `AssertionError` hides the cause. Raise
  `ValueError`, `KeyError`, `FileNotFoundError`, `RuntimeError` or a schema exception with concrete context: key
  path, file path, `run_id`, actual versus expected. `assert` belongs in tests and unreachable invariants.
- **`logging`, not `print`.** `logger = logging.getLogger(__name__)` in library and pipeline modules, with the
  `pass_id` in the record when working on a run. A CLI entry point may write its requested output or a structured
  summary to stdout; progress, warnings and errors go through `logging`.
- **UTF-8 everywhere.** Pass `encoding="utf-8"` on every text read and write, so a Windows codepage never corrupts
  YAML, JSON, CSV or Markdown. Normalize line endings deliberately when hashing text.
- **Timestamps.** Normalized acquisition times (pass-relative stream and per-point times) are `float64` simulation
  seconds, kept in structured arrays — never downcast to `float32`, never a homogeneous `float32` point matrix.
  Raw device clocks (`ts_ns`, `frame_start_ns`, `frame_end_ns`, clock origins) and wall-clock UTC are preserved
  alongside them ([SENSOR_FUSION §4](SENSOR_FUSION.md#4-recording-and-timing)).

## 4. Tests

Three tiers, by what they cost and what they can prove. Report which tier produced a number; never describe an
L1 probe as a full demonstration.

| Tier | Command | Cost | Proves |
|---|---|---|---|
| **L0** | `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` | ~2.5 min, no GPU | Every tracked non-Isaac behaviour: logic, contracts, configuration, the architecture rules. **The gate for every commit.** |
| **L1** | `& "$env:ISAAC_SIM_DIR\python.bat" tools\sim_probe.py --mode <ptz-video\|render-load\|short-pass\|mission-short>` | 1–3 min, GPU | That Isaac actually renders, captures and moves: a handful of updates with the real stage. The check for a `sim/` or rendering change. |
| **L2** | a full live mission through the viewer | ~20 min, GPU | End-to-end behaviour at milestone acceptance **only**. |

L1 exists so a single-module Isaac change is not verified by a twenty-minute demonstration. It writes under its
own `--out`, never into `runs/`, and `config/env/fast_smoke.yaml` shortens the schedule without touching one
measured geometry or calibration value (`tests/unit/portal_core/config/test_fast_smoke_env.py`).

Isaac Sim's bundled Python supplies numpy and unittest; `pytest` is not installed. Node.js is optional, for the
frontend logic tests, which skip with a reason when `node` is absent.

- **Cadence.** Run L0 in full before every commit and report the exact pass/fail counts. The current count lives
  in [FUSION_STATE.md](FUSION_STATE.md), nowhere else. Add the tests for a change in the same commit as the change.
- **A guard must keep guarding.** A boundary test that names the files it checks goes stale the moment one is
  moved, and then passes while checking nothing. Derive the list from the sources instead. Two such tests were
  found asleep on 2026-12-20, one of which had been hiding a real defect; prove a new guard is not vacuous by
  planting the violation it is meant to catch and watching it fail.
- **Keep logic testable.** Geometry, mathematics, time alignment, configuration validation and data contracts
  belong in pure, Isaac-free functions with unit tests.
- **Deterministic by default.** No wall-clock performance assertion in the default suite: a timing budget fails
  under machine load. Budgets are opt-in with `PORTAL_SIM_PERF_TESTS=1`, or reported by `tools/bench_fusion.py`
  against the configured budget. Liveness bounds ("does not hang") may stay, with a generous margin.
- **Layout.** `tests/unit/` mirrors the source tree, one test module per module; `tests/integration/` spans
  packages or processes; `tests/regression/` compares against frozen copies of replaced code, bit for bit;
  `tests/architecture/` holds the boundary checks; `tests/fixtures/` holds the synthetic builders and fakes, and
  is the only test code other tests import. One directory or module:
  `-m unittest discover -s tests/unit/fusion -t .` or `-m unittest tests.unit.fusion.lidar.test_motion`.
- **Never weaken, skip or rewrite a test to silence a regression.** An expected value changes only for an
  intended, documented behaviour change, in the same commit that makes it.
- **Isaac-dependent checks** — scene builds, capture runs, GPU benchmarks — may be run by the agent when
  needed for Isaac-side changes or verification. Do not start Isaac Sim during documentation-only, review, or
  non-Isaac tasks; list the Isaac checks as unverified instead.

The regression gate is the tracked non-Isaac suite. There is no recorded-run golden or scene snapshot: the
local-only P0 safety net was deleted on 2026-12-12
([PROJECT_STRUCTURE §5](PROJECT_STRUCTURE.md#5-version-control)). Isaac-side behaviour is covered by explicit
simulation runs, whose evidence goes in FUSION_STATE.

## 5. Evidence and workspace discipline

- **Git safety.** Do not push, merge, stash, reset or publish unless the user asks. Preserve unrelated
  working-tree changes. Never edit `assets/environments/projectroom/scan/`.
- **Truthful evidence.** Distinguish synthetic fixtures, replay, simulation and hardware. A plan, a preview image
  or a previous model's summary is not proof that a feature works. Inspect actual renders for visual changes.
  Report unavailable or unrun checks as unverified.
- **No silent mutation of the record.** Never quietly change a measured value, promote a planned item to completed
  work, or resolve a recorded conflict alone. Record the conflict and raise it with the user.
- **Handoff.** Recheck `docs/FUSION_STATE.md` before editing it and preserve newer entries. Record date, scope or
  branch, changed paths, rationale, the exact commands run, observed numbers, artifact locations, limitations and
  one concrete next step. When several workers run at once, only the assigned owner edits FUSION_STATE.md; the
  others return their handoff text in their report.
