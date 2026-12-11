# Rail Cart Inspection Portal | Viewer and Fusion Lab architecture

Revision 3 · 2026-12-11 · Seven instruments, four modalities, file-backed acquisition and interactive analysis

## 1. Project contract

Read the repository CLAUDE.md and docs/FUSION_STATE.md before working. This design supersedes the earlier generic fusion brief. Follow the latest user decisions and preserve the existing scene. Treat the pipeline below as planned until a run or test proves otherwise. Implement only the requested stage.

The goal is to identify which component of a moving cart exhibits an anomaly, when it was observed and which measurements support it. Use the same data readers and fusion algorithms for simulated runs and future lab recordings. Keep Isaac Sim imports inside generation and capture code.

| Input | Frame IDs under portal/ | Intended contribution |
|---|---|---|
| 2 Ouster OS0-64 | lidar_left, lidar_right | Metric geometry, surface coverage, motion and component position |
| 2 FLIR A70, 95° | thermal_left, thermal_right | Temperature anomalies near bearings and wheels |
| 2 passive microphone arrays | acoustic_left, acoustic_right | Abnormal sound and near-field source localization |
| 1 overhead RGB | rgb_top | Appearance, cart outline and visible components |

The presentation camera is for demonstrations only. The two LiDARs provide measured 3D geometry. Use separate left and right calibrations. Resolve model details and rates from config/sensors.yaml. Do not infer hardware from old mounting labels.

## 2. System architecture

```mermaid
flowchart TD
    C[Measured configuration and pass plan] --> D[Display pass]
    C --> T[Test pass]
    D --> R[Overhead RGB]
    D --> P[Presentation view]
    T --> L[Left and right LiDAR]
    T --> H[Temperature synthesis]
    T --> A[Waveform synthesis]
    T --> G[Restricted evaluation truth]
    R --> B[Seven recorded streams]
    L --> B
    H --> B
    A --> B
    B --> S[Time and frame alignment]
    S --> M[Cart motion and component association]
    M --> F[Evidence per component]
    F --> J[Defect alert JSON]
    J --> E[Offline evaluation]
    G --> E
    B --> W[Viewer gateway]
    P --> W
    W --> U[Web Viewer and Fusion Lab]
    F --> W
    E --> V[Evaluation panel]
```

**Generation boundary.** The simulator may use semantic masks to synthesize temperatures and source trajectories to synthesize sound. The fusion engine receives measured arrays, timestamps, calibration and sensor health. Exclude labels.json, truth/, semantic IDs, ideal poses of moving parts, injected clock errors and defect parameters from its input. Give the reader an allowlist of manifest fields. Evaluate predictions separately. Derive cart IDs from pass metadata or tracking.

**Runtime boundary.** Windows 11, Isaac Sim 6.2, PowerShell, project-local paths via pathlib. Write files locally. Preserve ROS-style frame names without adding a ROS dependency. Consult installed 6.2 APIs before coding. Keep GUI experiments reproducible in standalone scripts or USD. Keep python_server bound to localhost.

## 3. Geometry and acquisition

- Source precedence for dimensions is measured lab configuration, then the reference architecture, then clearly marked placeholders. Preserve conflicting reference values in YAML comments. Ask about unresolved conflicts. Use config/lab_room.yaml for registration, portal.yaml for the test rig, cart_model.yaml for mesh geometry, sensors.yaml for mounting and profiles, temperatures.yaml for thermal synthesis and presentation.yaml for viewpoints.
- World equals portal. X follows travel, positive Y is left, Z is up, rail surface is zero. Use meters. The arch is asymmetric. Use the actual optical or acoustic origin for working distance and physical housings plus brackets for clearance.
- Compute swept cart geometry over its usable path with configurable tolerances. Report minimum signed clearance, closest cart surface distance, occluded area, observable components and blind zones per instrument. Separate nominal results from tolerance-qualified results until tolerances are approved.
- Verify overhead coverage across the configured lens-body sweep. Check the project target of 1.10 m across and 0.73 m along the track at roof height. For opposing LiDARs, check valid point coverage by side, elevation ring and distance. Record the limits of simulated crosstalk. Check thermal focus and field coverage. Include the upstream acoustic brackets in collision checks.

### Two passes, one trajectory

1. Persist a pass plan with seed, speed, initial position, time grid, scenario settings and configuration hashes. Use the existing /World/Cart parent and /World render_pass variants. Warm up before establishing each acquisition origin.
2. Run display with the splat cart and room. Wait for display_cart to appear before saving RGB. Keep /World/Presentation/camera separate from rgb_top. Do not use the overlay variant for acquisition.
3. Run test separately with mesh cart, portal and simplified room. Record both LiDAR streams, thermal synthesis inputs and moving acoustic sources. Use separate scans or processes. Avoid per-frame variant changes.
4. Match the runs by pass ID, plan hash and local simulation time. Verify shared trajectory samples before combining outputs. Report frame gaps and differences between mesh and splat silhouettes. Reject mismatched passes. Do not silently interpolate across reset boundaries.
5. Track the observed project-specific 6.2 issues in FUSION_STATE.md. Record actual sensor rates, time ranges, invalid frames and anomalies in each run summary.

### Signal models

| Stream | Starting profile from project notes | Validation |
|---|---|---|
| LiDAR | OS0-64, 1024 columns at 10 Hz. Check native configuration first. If needed, select alternating rings from a 128-channel profile | Verify effective ring IDs, per-point times, scan duration and near-range overrides. Log any approximation and missing returns |
| Thermal | 640 × 480 at 30 Hz. Map component temperatures to visible pixels, blur, add seeded noise and quantize | Save float32 °C arrays and preview PNGs. Document noise assumptions, quantization scale, focus and uncalibrated distortion |
| Acoustic | Placeholder 64 microphones per side, 200 kHz. Generate delayed and attenuated signals plus noise using moving sources | Store float32 Pa. Use spherical propagation delays for near-field delay-and-sum. Test direct path first. Report reflections only when modeled |
| RGB | Overhead 3840 × 2160 at 30 Hz, nominal 90° horizontal field | Check orientation, black frames, blur and cart visibility. Record ideal optics assumptions |

The acoustic system is passive. Never estimate range by an assumed transmitted pulse. The current splat appearance does not automatically reflect mesh edits. Mark affected RGB defect evidence unavailable until a corresponding visual change is implemented.

## 4. Recording and timing

Keep the existing runs/pass_XXXX/ layout. All acquisition times use float64 simulation seconds relative to the pass origin. Retain each raw clock origin and conversion in manifest.json. Preserve precision in filenames and per-point fields. Never store timestamps in a homogeneous float32 point matrix.

| Relative path | Contents |
|---|---|
| manifest.json | Seed, speed, defect settings, geometry, sensor profiles, version, config hashes, clock origins, pass mapping and capture diagnostics |
| rgb/ | PNG by simulation time |
| lidar_left/, lidar_right/ | NPY points with x, y, z, intensity, ring, t. Document coordinate frame and dtype |
| thermal_left/, thermal_right/ | NPY temperature matrices with timestamped false-color PNG previews |
| acoustic_left/, acoustic_right/ | waveform.npy in channels × samples and meta.json with start time, sampling rate, microphone coordinates and units |
| labels.json and truth/ | Evaluation-only defect labels, cart_trajectory.csv and sound_sources.npz |

For sample index i, use t = t_start + i / sample_rate. Associate audio windows by their time bounds and record any algorithmic delay. Compare RGB and thermal acquisition times with the relevant LiDAR returns. A 10 Hz sweep spans roughly 0.1 s, during which a cart at 0.5 m/s moves 5 cm. Preserve per-point times for motion correction. Use estimated motion for compensation.

**Clock experiment.** Preserve clean inputs. Perturb each stream with seeded offset, jitter and drift. Correct from observable timing cues or shared triggers. Keep injected parameters hidden from the correction algorithm. Record residuals against clean times, median absolute error, p95, dropped matches and coverage. Plot injected versus residual error. Account for acquisition position and acoustic propagation separately. The nominal 0.16 m upstream bracket displacement at 0.5 m/s corresponds to 0.32 s between crossings of the two mounting planes. This is a geometry effect, not a universal clock correction. Use the same metrics for later PTP or hardware trigger measurements.

## 5. Component-level fusion

1. **Geometry.** Transform left and right returns to portal coordinates using their calibrated poses. Remove stationary structures using a recorded empty-scene baseline. Fit cart motion along X and retain uncertainty. Check left-only, right-only and combined performance.
2. **Association.** Track candidate components in cart coordinates using estimated position, travel direction, known axle spacing and side. Define axle numbering once in configuration. Compare projections only where surfaces are visible to both sensors. A top camera may never see a side bearing.
3. **Modality evidence.** Use calibrated optical projection for visible RGB features and thermal regions. Compare local temperatures to a healthy baseline. Beamform audio windows near candidate wheels and compare spectra with healthy recordings. Record time, location, signal quality and supporting sensor for each observation.
4. **Decision.** Group by pass, component and time window. Begin with transparent, configurable per-defect rules. Require temperature evidence for overheating and audio evidence for abnormal sound. Geometry can locate either finding. Do not count missing or occluded measurements as healthy votes. Deduplicate repeated observations and abstain when association is ambiguous.
5. **Output.** Preserve the downstream contract below. List only sources that actually support the reported decision. Document the score definition before treating confidence as a probability. Keep diagnostic details in a sidecar. Clean passes emit an empty defects array.

Example payload for interface tests only:

```json
{
  "pass_id": "pass_0001",
  "cart_id": "SIM-0001",
  "timestamp": 1.245,
  "defects": [
    {
      "type": "bearing_overheat",
      "component": "bearing",
      "location": "axle_1_left",
      "confidence": 0.91,
      "evidence": ["thermal_left", "lidar_left"]
    }
  ]
}
```

## 6. Verification roadmap

These are candidate milestones. The current scope preserves the scene-only repository. Begin implementation only when requested.

| Stage | Evidence required |
|---|---|
| M0 Scene audit | Confirm config hashes, variants, frame names, visibility, housing clearances and unresolved dimensions |
| M1 Dual LiDAR | Empty and moving passes, independent and merged clouds, per-ring hit plots, near-field coverage and monotonic times |
| M2 Two-pass alignment | Pair RGB and mesh observations with matched trajectory and recorded residuals. Inspect shared visible regions and exclusions |
| M3 Thermal and acoustic | Healthy and single-fault runs on both sides. Validate temperature maps and sound localization independently |
| M4 Seven-stream fusion | Recover the correct axle and side, test clean cases, missing streams and conflicting evidence. Validate alert schema and truth isolation |
| M5 Robustness | Sweep offsets, jitter, drift, speed and noise. Report per-defect precision, recall, false alerts per pass, component attribution accuracy and abstention rate |

Use held-out pass IDs for evaluation. Compare single-modality baselines with fused decisions on the same runs. Score only observable defects and report excluded cases. Simulation validates the pipeline under its signal assumptions. Recheck optics, thermal response, interference and acoustic reflections with physical recordings.

## 7. Interactive Web Viewer

The Viewer and Fusion Lab are core deliverables. Reuse the existing stage and presentation presets. Keep the frontend independent of Isaac Sim and the analysis pipeline callable without a browser. The following contracts are design proposals. Inspect existing code before selecting a framework or declaring any endpoint available.

```mermaid
flowchart TD
    A[Headless capture workers] --> B[Recorded pass and index]
    A --> C[Live preview buffers]
    B --> D[Replay reader]
    D --> E[Session controller]
    C --> E
    E --> F[Aligned observations]
    F --> G[Fusion and tracking]
    F --> H[Web gateway]
    G --> H
    H --> I[Viewer]
    I --> J[Fusion Lab selections]
    J --> G
    I --> K[Playback commands]
    K --> E
    E --> L[Local simulation control]
    L --> A
```

### Operator workflow

Open a pass, choose a source and inspect a cart crossing. Pause at a wheel, open Fusion Lab, compare two combinations at the same time, then follow a detection back to its sensor samples. Export the experiment and alert. The persistent header shows source, pass ID, state, simulation time, playback rate and health. Retain the timeline position, selected component and current run across pages.

| Workspace | Primary interaction | Visible result |
|---|---|---|
| Overview | Start, pause, resume, reset, change rate and select Overview, Trackside, Portal or Follow Cart | Large presentation render, timeline, recording status, actual achieved speed and sensor health |
| Sensors | Select any configured device and inspect a sample | Raw data, units, capture time, sample age, profile, pose, calibration, FOV, target vs measured rates, throughput, drops and quality flags |
| Fusion Lab | Choose inputs, algorithm, parameters, common frame and A/B variants | Linked views, coverage, alignment residuals, evidence and reproducible selections |
| 3D Reconstruction | Orbit, pan, zoom, measure and adjust the accumulation interval | Motion-compensated cart-frame points, scale, observed surfaces, gaps and coverage definition |
| Tracking | Pick a track or component in top view | Oriented box, trajectory, position, velocity, observation age and measured vs predicted state |
| Calibration | Toggle frusta, blind zones, clearance, reference planes and residual plots | Per-device distances, overlap, occlusions, time offset and geometry sweep report |
| Defect Analysis | Filter by axle, side, time and defect type. Select supporting evidence | Linked image, point cluster, temperature or audio window, score meaning and JSON export |
| Experiments | Clone a run plan, vary one condition, rerun and compare | Seed, versioned configuration, progress, metric deltas, data exclusions and downloadable report |

**Sensor detail.** RGB shows native pixels and optional detections. LiDAR supports range, intensity, ring and device coloring. Thermal exposes numerical °C values under the cursor, min/max and a shared color scale. Acoustic shows channel waveform, spectral view, beamforming map, time window and array geometry. Distinguish waveform sampling rate from display refresh rate. Show synthetic labels for thermal and acoustic data. Use downsampled previews where necessary and preserve full-resolution files.

### Time and control behavior

- **Replay.** Use a single float64 pass-relative cursor. Seek by index, step by a selected reference stream and freeze sample IDs on pause. Show the actual nearest time and offset for each channel. Reject out-of-tolerance samples and crossing run boundaries. Reset seeks to the beginning. Camera selection is limited to recorded viewpoints.
- **Live.** Use actual Headless Isaac Sim frames. Acknowledge commands after worker state changes. Reset starts a new acquisition epoch with clean queues and a new origin. Never rewind a running LiDAR clock. Distinguish requested simulation speed from achieved sim seconds per wall second.
- **Two-pass constraint.** A display-only worker can supply the presentation view and overhead RGB. A test-only worker can supply the complementary measurements. Start with sequential recording and synchronized replay. Enable joint live fusion only after separate workers demonstrate a shared plan, aligned timestamps and sustainable GPU memory usage. Otherwise show unavailable channels or separately labeled replay. Never pair live and prerecorded inputs as one live observation.
- **Failure behavior.** Show loading, warm-up, stale, disconnected, incomplete and unsupported states. Clear obsolete results after seeking, reset or changing input. Bound preview queues and drop old previews before starving acquisition. Count recording loss separately. A browser disconnect must not silently destroy the run.

## 8. Fusion Lab

Use a left input panel, a central linked 3D and image view, a right inspection panel and a shared timeline. Discover available devices from the run metadata and expose their individual IDs. Provide select-all, clear, solo, compare and save actions. Keep a visible list of exclusions with reasons.

| Recipe | Required observations | Processing and interpretation |
|---|---|---|
| Dual LiDAR | Both LiDARs | Transform to portal coordinates, preserve point source IDs, correct moving returns, inspect blind areas against either single side |
| RGB projection | One or both LiDARs and rgb_top | Project only visible points using calibrated optical axes, image bounds and occlusion checks. Keep unmatched points uncolored |
| Thermal mapping | At least one LiDAR and a thermal frame with overlapping coverage | Attach °C, frame ID and residual to visible surfaces. Flag missing pixels. Avoid inferring temperature from palette colors |
| Acoustic localization | A configured array and candidate geometry for 3D association | Overlay a near-field response map or a constrained source estimate. Show ambiguity and spatial resolution. A single array peak alone does not establish a unique 3D point |
| Component fusion | Estimated cart motion and relevant evidence streams | Group by axle, side and time. Explain which modality supports a defect and which locates it. Abstain on ambiguous association |

Single-device inspection remains available even when a recipe cannot run. Disable invalid recipes with the missing prerequisites. The first comparison should be left-only versus dual LiDAR, followed by right-only versus dual LiDAR. For a multimodal example, select both LiDARs, RGB and both thermal cameras. Add the acoustic pair to inspect a suspected bearing. Display RGB and temperature on separate selectable layers with distinct legends.

**A/B semantics.** Lock pass, acquisition window, coordinate frame, camera pose and metric definition. Keep the same scale for comparable values. Record which input, algorithm or parameter differs. Changing computational inputs invalidates derived results. Hiding a layer only changes rendering. Label cached results with the selection that produced them and discard late responses from obsolete requests. Show results for missing data as unavailable. For geometry coverage use a common reference surface or explicit shared ROI and denominator. Never equate higher point count with better coverage.

**Reconstruction and tracking.** Estimate along-track motion from observations. Transform cart returns into a common cart frame at their individual times, then accumulate over a selectable window. Keep static background separate. Expose observed surfaces, gaps and registration residuals. Estimate signed velocity from elapsed simulation time. Compare against trajectory or mesh truth only in evaluation. Report RMSE, coverage and valid sample counts together.

## 9. Data and integration contract

Extend the pass layout additively. Keep existing runs readable. Prefer a sidecar index generated from existing data when available. Proposed additions:

| Path under runs/pass_XXXX/ | Purpose |
|---|---|
| presentation/<preset>/ | Isaac Sim rendered frames or video with timestamp mapping. Independent of the seven instruments |
| viewer/index.json | Stream IDs, units, frame IDs, sample times, relative payload references, source type, render pass and missing ranges |
| experiments/<experiment_id>/selection.json | Frozen A/B recipes, source references, calibration and software revisions |
| experiments/<experiment_id>/results/ | Derived clouds, measurements, alerts, quality diagnostics, metrics and report |

Example saved comparison, with illustrative IDs only:

```json
{
  "pass_id": "pass_0001",
  "source": "replay",
  "plan_hash": "example-plan",
  "calibration_id": "example-rig",
  "time_window_s": [1.0, 1.5],
  "cursor_s": 1.245,
  "frame": "portal",
  "algorithm": "portal_cloud",
  "algorithm_version": "example-v1",
  "parameters": {"motion_compensation": true},
  "A": {"inputs": ["lidar_left"]},
  "B": {"inputs": ["lidar_left", "lidar_right"]},
  "view": {"color_by": "source", "linked_cameras": true}
}
```

The saved run must also resolve the exact sample IDs, tolerances, units and parameter values used. Preserve raw data. Keep evaluation-only labels out of the normal observation API. Distinguish display settings from computation parameters in the cache key.

**Gateway responsibilities.** Expose run discovery, stream metadata, time-indexed samples, acknowledged controls, comparison jobs, job status and export. Use existing interfaces where possible. A local HTTP API with event streaming and binary media is a candidate. Send pass ID, acquisition epoch, request ID, sensor ID and sim time alongside each preview. Use bounded, cancellable jobs for expensive comparisons. Never expose the Isaac Sim Python execution port to the browser. The viewer must be able to replay a saved pass without an Isaac Sim installation.

## 10. Viewer acceptance checks

| Stage | Demonstration | Evidence to retain |
|---|---|---|
| V0 | Inventory stage, sensor registry, recorded streams, presets and missing capture code | Paths, config hashes and unsupported channels |
| V1 | Replay a short pass, pause on a wheel, seek backward, step and switch pages. Try a missing frame | Same cursor and sample identities across pages, explicit gaps, no fabricated frames |
| V2 | Compare a single LiDAR with both, hide a layer, change inputs and reopen the saved experiment | Layer toggle preserves numerical output. Input change recomputes. Reload resolves the same sample set and metrics within documented tolerance |
| V3 | Inspect RGB, thermal and acoustic evidence on the same estimated component. Disable one input. Review track and geometry | Linked observations, units, uncertainty, unavailable states, no unsupported evidence in exported alerts |
| V4 | Run headless controls, reset and reconnect. Repeat a seeded clock or dropout experiment | New run isolation, measured capture and preview rates, GPU usage, before/after errors, replay reproducibility and explicit limits on live modes |

Treat numerical thresholds as configurable until accepted. Test an empty pass, a clean cart, a known single defect and conflicting observations. Report precision, recall, F1, localization error, coverage, dropped samples and processing latency where meaningful. Rendering performance and algorithm accuracy are separate outcomes.
