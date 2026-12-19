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
metadata.

**Allowed in code:** mathematical and documented physical constants; unit conversions; file-format and schema key
names, `dtype` definitions (`LIDAR_DTYPE`), enum values and allowlist key sets (`OBSERVATION_MANIFEST_KEYS`);
deterministic inputs, fixtures and tolerances inside `tests/`.

When adding a parameter to `config/*.yaml`, give it a comment naming its source — lab measurement, hardware
datasheet, user decision, or provisional placeholder. When in doubt about a value, put it in `config/`.

## 2. Configuration

One typed loader: `portal_core/config/loader.py` `load_config`, schema in `portal_core/config/schema/` (one module
per YAML file), cross-file rules in `portal_core/config/validation.py`. `yaml.safe_load` plus raw dict indexing
anywhere else is prohibited (`tests/architecture/test_config_access.py`).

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

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests
```

Isaac Sim's bundled Python supplies numpy and unittest; `pytest` is not installed. Node.js is optional, for the
frontend logic tests, which skip with a reason when `node` is absent.

- **Cadence.** Run the full non-Isaac suite after every change and report the exact pass/fail counts. The current
  count lives in [FUSION_STATE.md](FUSION_STATE.md), nowhere else.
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
- **Isaac-dependent checks** — scene builds, capture runs, GPU benchmarks — run **only with explicit user
  approval**, never self-approved by an agent. Never start Isaac Sim during a documentation, review or non-Isaac
  task; list the Isaac checks as unverified instead.

The regression gate is the tracked non-Isaac suite. There is no recorded-run golden or scene snapshot: the
local-only P0 safety net was deleted on 2026-12-12
([PROJECT_STRUCTURE §5](PROJECT_STRUCTURE.md#5-version-control)). Isaac-side behaviour is covered only by explicit
user-approved runs, whose evidence goes in FUSION_STATE.

## 5. Evidence and workspace discipline

- **Git safety.** Do not commit, push, merge, stash, reset or publish unless the user asks. Preserve unrelated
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
