# Rail Cart Inspection Portal | Architecture

Revision 9 · 2026-12-17 · Nine instruments, four modalities, file-backed acquisition and interactive analysis.

**How to read this document.** Sections marked *implemented* describe the code as it stands. Where this document and
the code disagree, the code wins and this document is wrong. Sections marked *design intent* describe work that has
not been built. They are not a contract, and nothing in them may be cited as available.
[FUSION_STATE.md](FUSION_STATE.md) says which is which today; requirements and measured data are in
[PROJECT_SPEC.md](PROJECT_SPEC.md); the workflow is in [AGENTS.md](../AGENTS.md).

## 1. Project contract

The goal is to identify which component of a moving cart exhibits an anomaly, when it was observed and which measurements support it. Use the same data readers and fusion algorithms for simulated runs and future lab recordings. Keep Isaac Sim imports inside generation and capture code. The V4 Single Pass design remains in force.

| Input | Frame IDs under portal/ | Intended contribution |
|---|---|---|
| 2 Ouster OS0-64 | lidar_left, lidar_right | Metric geometry, surface coverage, motion and component position |
| 2 FLIR A70, 95° | thermal_left, thermal_right | Temperature anomalies near bearings and wheels |
| 2 passive microphone arrays | acoustic_left, acoustic_right | Abnormal sound and near-field source localization |
| 3 RGB cameras | rgb_top, rgb_left, rgb_right | Top appearance, wheels, side frame and visible components |

The presentation camera is for demonstrations only. The two LiDARs provide measured 3D geometry. Use separate left and right calibrations. Resolve model details and rates from the files in config/sensors/. Do not infer hardware from old mounting labels.

## 2. System architecture

```mermaid
flowchart TD
    C[Measured rig and seed] --> S0[Single Pass USD stage]
    BG[Static 3DGS lab] --> S0
    MC[One segmented mesh cart] --> S0
    S0 --> R[Top and side RGB]
    S0 --> P[Presentation view]
    S0 --> L[Left and right LiDAR]
    S0 --> H[Thermal synthesis]
    S0 --> A[Waveform synthesis]
    S0 --> G[Restricted evaluation truth]
    R --> B[Nine recorded streams]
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

**Runtime boundary.** Windows 11, Isaac Sim 6.3, PowerShell, project-local paths via pathlib. Write files locally. Preserve ROS-style frame names without adding a ROS dependency. Consult installed 6.2 APIs before coding. Keep GUI experiments reproducible in standalone scripts or USD. Keep python_server bound to localhost.

## 3. Geometry and acquisition

- Source precedence for dimensions is measured lab configuration, then the reference architecture, then clearly marked placeholders. Preserve conflicting reference values in YAML comments. Ask about unresolved conflicts. Use config/scene/lab_room.yaml for registration, portal.yaml for the test rig, cart_model.yaml for mesh geometry, sensors.yaml for mounting and profiles, temperatures.yaml for thermal synthesis and presentation.yaml for viewpoints.
- World equals portal. X follows the track (the cart travels −X since 2026-12-16; direction = sign(x_end − x_start), velocities are signed and fusion handles either sign), positive Y is left, Z is up, rail surface is zero. Use meters. The arch is asymmetric. Use the actual optical or acoustic origin for working distance and physical housings plus brackets for clearance.
- Compute swept cart geometry over its usable path with configurable tolerances. Report minimum signed clearance, closest cart surface distance, occluded area, observable components and blind zones per instrument. Separate nominal results from tolerance-qualified results until tolerances are approved.
- Verify overhead coverage across the configured lens-body sweep. Check the project target of 1.10 m across and 0.73 m along the track at roof height. For opposing LiDARs, check valid point coverage by side, elevation ring and distance. Record the limits of simulated crosstalk. Check thermal focus and field coverage. Include the upstream acoustic brackets in collision checks.

### Single Pass acquisition

One run_id covers one complete traversal in one Isaac Sim process, stage and continuous simulation timeline. Keep the existing pass_id for the physical crossing. One traversal can require several render products, sensor ticks and GPU operations. Never rerender the traversal to acquire another modality.

1. Compose the cleaned, registered stationary lab from assets/environments/projectroom/derived/gs_cart_removed.usdc and the measured mesh rig. Mount only the articulated-by-part mesh under /World/Cart. Keep the cart-only splat outside the production stage. Preserve existing transforms, IDs and source assets. Avoid overlapping full-room meshes or duplicate splat copies of the rails, portal and retired instruments.
2. Bind RGB, both scanners, both thermal label cameras, microphone source transforms and the separate presentation camera. Hold the cart at its start pose while the background settles. Inspect stable frames, expected visible geometry and valid writer output. Discard warm-up samples and scans spanning the boundary. Establish a common time origin without rewinding.
3. Advance the stage from one owner. Compute cart pose once per simulation step. Stamp each observation at acquisition rather than receipt. Keep scan bounds and per-return times. Sample source transforms for audio interpolation. Log every sequence gap and never substitute a frame from another run.
4. Record enough intermediate data to synthesize thermal and acoustic signals asynchronously without loading the scene again. Keep masks and ideal trajectories in generation-only storage. The Viewer distinguishes pending, synthesized, missing and observed streams. Close the manifest after workers flush or mark the run incomplete.
5. Use the same recording for live previews, replay and Fusion Lab comparisons. Different speeds, seeds or physically changed defects are distinct experiments. Diagnostic stills and controlled validation runs never supply missing production samples.

### Visual matching protocol

The visual target is the photographed cart as represented by its original 3DGS, including the open frame and material cues. A mesh can closely match selected views. Missing surfaces, view-dependent highlights and reconstruction artifacts prevent a guaranteed pixel match from every angle.

| Step | Work | Evidence |
|---|---|---|
| Reference | Preserve assets/environments/projectroom/derived/gs_cart_only.usdc, source photos when available and ReferenceCameras. Save reference stills offline with camera transforms, lens, exposure and cart pose | Matched reference set plus held-out viewpoints |
| Shape | Replace solid side panels with open triangular trusses. Fit wheel flanges, tread, hubs, bearings, axles, crossbeam and electronics enclosure. Keep axle and side IDs stable | Measured dimensional residuals, aperture silhouettes and per-part registration |
| Appearance | Unwrap UVs per part. Project visible, unoccluded reference colors from multiple views, blend seams and remove baked highlights. Tune base color, metallic response, roughness and normals separately | Close-ups of red wheels, dark tread and metal under matched lighting |
| Review | Compare top, both sides, front and rear oblique views and presentation close-ups at matched poses. Include a held-out view and a moving playback | Side-by-side images, masked error maps, edge alignment, temporal flicker review and a list of unresolved differences |

Compute silhouette IoU per view as intersection area divided by union area. Report the worst view and mean. Compare to the historical 0.88 only with matching masks, cameras and cropping. On valid shared foreground, report mean absolute RGB error in a specified common color space. Show holes and geometric misses separately. Treat unknown surfaces and missing dark tread in the scan as uncertain. Prioritize measured dimensions over agreement with artifacts. Keep visual textures separate from simulated temperature, acoustic and LiDAR response parameters. No numerical acceptance threshold has been approved. Since 2026-12-11 the foreground of each render is its finite distance_to_image_plane (config/subjects/cart_validation.yaml mask_source: depth), not the difference from an empty render, whose background is the dome colour and changes with lighting. Reference splats that the configured cart envelope cannot contain (below the flange bottom, or below the bolster web outside the wheel solids) are hidden by a session-layer opacity override; the count is recorded in metrics.json. Numbers from the earlier difference masks with raw GS debris are not comparable.

### Background and performance checks

- Inspect the lab without the cart at its original parked location. Remove residual tread, floating points, old sensors and duplicated edges in a derived asset. Preserve the original registration and hash every edit recipe.
- Compare each scanner against a controlled background-disabled diagnostic using the same static poses. Classify expected wall returns separately from ghost points in the track corridor. Check nearest surface distances, per-ring coverage, occlusion and cart-hit loss. Inspect thermal masks for invalid background classes. Do not assume device-specific visibility filtering.
- If contamination persists, trim the offending region or replace only that region with measured geometry. Repeat the check. Mark affected outputs unvalidated until resolved. Post-filtering cannot recover returns lost to occlusion.
- On the RTX 5080 16 GB, benchmark warm-up separately from steady operation. Report wall time per traversal, simulated time divided by wall time, peak VRAM, actual sensor rates, lost frames and p95 preview latency. Compare only like-for-like captures. No speedup is assumed.

| Proposed profile | All three RGB instruments | Presentation | Other channels |
|---|---|---|---|
| Live Viewer | 1224 × 1024 (2×2 binned) at 20 Hz | One active preset at 720p, 60 frames per sim s (every update; 15 until 2026-12-23) | Both scanners at configured rates, thermal preview up to 15 Hz, asynchronous audio |
| Dataset | 2448 × 2048 (full sensor, Basler a2A2448-23gcBAS, user selection 2026-12-14) at 20 Hz | Optional | Configured full rates, loss accounting, deferred audio from recorded source samples |

Treat these as initial settings. RGB resolution is a configuration setting (`sensors.rgb.profiles.<profile>.resolution`, optionally `sensors.rgb.camera_overrides.<id>.<profile>`); any even size with the sensor aspect up to `sensors.rgb.sensor.resolution` (and up to `sensor.max_fps`) is selected by editing config only, intrinsics follow from the lens focal length, sensor size and resolution, and each manifest records the effective values. Resolve calibration at the actual image dimensions. Reduce preview load first. Record any changes in capture resolution or cadence. Never alter the dataset profile to meet a display frame budget.

### Signal models

| Stream | Starting profile from project notes | Validation |
|---|---|---|
| LiDAR | OS0-64, 1024 columns at 10 Hz. Check native configuration first. If needed, select alternating rings from a 128-channel profile | Verify effective ring IDs, per-point times, scan duration and near-range overrides. Log any approximation and missing returns |
| Thermal | 640 × 480 at 30 Hz. Map component temperatures to visible pixels, blur, add seeded noise and quantize | Save float32 °C arrays and preview PNGs. Document noise assumptions, quantization scale, focus and uncalibrated distortion |
| Acoustic | Placeholder 64 microphones per side, 200 kHz converter, 50 kHz delivered. Generate delayed and attenuated signals plus noise using moving sources | Store float32 Pa. Use spherical propagation delays for near-field delay-and-sum. Test direct path first. Report reflections only when modeled |
| RGB | Top and two side cameras, Basler ace 2 R a2A2448-23gcBAS (IMX547, global shutter): 2448 × 2048 dataset / 1224 × 1024 live at 20 Hz (23 fps is the sensor maximum, [USER 2026-12-19]); lenses 3.5 mm top (87.6° × 77.4°) and 4 mm sides (80.0° × 70.1°), FOV derived from focal length and sensor size; OpenCV pinhole distortion coefficients (zero = ideal) | Check orientation, black frames, blur and cart visibility. Record ideal optics assumptions |

The acoustic system is passive. A structural defect edits the shared mesh once. Verify that its visible silhouette, eligible LiDAR returns, semantic masks and attached sources reflect the same change. A temperature-only or audio-only anomaly does not imply a visible defect.

## 4. Recording and timing

Keep the existing runs/pass_XXXX/ layout. All acquisition times use float64 simulation seconds relative to the pass origin. Retain each raw clock origin and conversion in manifest.json. Preserve precision in filenames and per-point fields. Never store timestamps in a homogeneous float32 point matrix.

**Recording ids are timestamps** (`pass_YYYYMMDD_HHMMSS`, local time) since 2026-12-18, the user's choice. A counter had to scan every existing directory to find the next free number, so the id depended on what else happened to be on disk and said nothing about when the recording was made; a timestamp sorts chronologically by name and survives recordings being moved or deleted. Two recordings inside one second get a `_2` suffix rather than overwriting. `portal_core.runs.writer.new_pass_id()` issues one without creating a directory, which a live pass needs: it carries a `pass_id` on the live channel whether or not it will be saved.

**A live pass is saved only when asked** ([USER 2026-12-18]). `start {"save": true}` writes `runs/<pass_id>/`; `start` alone fuses and publishes the pass but writes nothing. A pass writes as it goes (a `.npy` per LiDAR scan, a PNG per frame), so the choice has to be made before it begins. An unsaved pass still delivers, gates, counts and previews every frame. Only the disk writes are skipped, so the performance page has data either way.

| Relative path | Contents |
|---|---|
| manifest.json | Seed, speed, defect settings, geometry, sensor profiles, version, config hashes, clock origins, single-pass scene mode, background and mesh hashes, active profile, warm-up bounds and capture diagnostics |
| rgb_top/, rgb_left/, rgb_right/ | Lossless RGB PNG by simulation time plus frames.json |
| lidar_left/, lidar_right/ | NPY points with x, y, z, intensity, ring, t. Document coordinate frame and dtype |
| thermal_left/, thermal_right/ | NPY temperature matrices with timestamped false-color PNG previews |
| acoustic_left/, acoustic_right/ | waveform.npy in channels × samples (float32 Pa) and meta.json with sampling rate, microphone coordinates, units and the time window of every 0.1 s block |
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
  "pass_id": "pass_20261218_143052",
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

### Live channel and online fusion (implemented in M1, 2026-12-11)

"Real time" means option A (user decision): fusion keeps up with the data, producing a result for every scan within one scan period (0.1 s), while the simulator itself may run slower than wall clock. The capture process writes every scan to runs/ and, with `--live`, also publishes it on a localhost TCP channel (portal_core.live; 127.0.0.1 only, never the python_server port). Each subscriber receives an allowlisted observation manifest first, then scans through a bounded queue; when a subscriber falls behind, the oldest live messages are dropped and counted, recording is never affected. `Run.iter_scans()` (replay, optionally paced at simulation rate) and `LiveSource.iter_scans()` yield the same scan dictionaries, so the same fusion code runs live and on recordings, and later on hardware recordings.

LiDAR scene model: RTX returns from meshes are kept; returns from the 3DGS (object ID mapped to no prim) are re-cast on the GPU (warp, sim/acquisition/lidar/raycast.py) along the same ray against the LiDAR-visible meshes: the unified room mesh (sim/scene_builder/environment/room_unified.py: one committed asset holding walls, pillars, floor, rails and the portal frame), the instrument housings and the cart at each ray's own time. The room mesh has no ceiling (removed by the user, who accepts the consequence, because the room is not an inspection target), so rays above about +16 degrees elevation return nothing: measured hit rates for 4096 OS0 rays are 82.8 % and 74.7 %. Re-casting RTX's own mesh hits agrees to 1.5 mm median. Capture then adds seeded Gaussian range noise from the REV8 datasheet precision curve (lidar.yaml range_noise: 1σ 0.25 cm, rising to 1.5 cm at 35 m beyond 15 m). Range bias (±1.25 cm accuracy), intensity and dual returns are not modelled.

Online dual-LiDAR fusion (fusion/online.py, parameters in config/fusion/fusion.yaml) runs these steps:

1. Emulated device: ring subset, minimum range. Then the portal frame.
2. **Object segmentation**: ground removal at the rail top, voxel-connectivity clustering, and identification of the cart cluster by its measured envelope, its position over the track and, across scans, its travel along the rails. Every other cluster is reported as an unclassified track and kept out of the cart pipeline.
3. Along-track motion by scan-to-model registration of each scan against the accumulated cart model. Binary X-Z occupancy cross-correlation is used only to bootstrap. Point-count profiles and scan-to-previous-scan correlation are biased towards zero, because the visible window is fixed to the sensor.
4. Per-point motion compensation using each point's own timestamp.
5. Cart-frame accumulation, keeping voxels observed in at least two scans.

Truth is used only by evaluation and the diagnostic viewer colouring.

### Data-level RGB-to-LiDAR colouring (implemented 2026-12-14)

User decision 2026-12-14: the Fusion view shows a colour 3D cart by default. All colouring math is in `fusion/rgb/colouring.py` (`RgbColouriser`, owned by `OnlineLidarFusion`; parameters `config/fusion/fusion.yaml` `rgb_colour`, typed in `portal_core.config.schema.fusion.RgbColour`); the pure vectorised projection `portal_core.calibration.pinhole.project_points` reproduces `project_point` (ideal pinhole bit for bit, OpenCV Brown-Conrady otherwise). Per accumulated LiDAR scan:

1. **Frame choice.** For every RGB instrument in the manifest, the buffered frame (current acquisition only, `frame_buffer_s`) nearest in simulation time to the scan's mean foreground-point time, if within `max_frame_offset_s` (0.05 s; 20 Hz frames are 50 ms apart, [USER 2026-12-19]; 43 ms at the earlier 23 Hz). No interpolation, no reuse across epochs; a camera without such a frame contributes nothing.
2. **Motion compensation.** A return acquired at `t_i` is moved to the frame time `t_f` by `v_est · (t_f − t_i)` along +X (fusion's estimated along-track motion, never truth). The accumulated cart model (cart-frame voxel positions) is placed at the frame time with the same displacement model.
3. **Projection** through the frame's recorded calibration (`frame.camera` live, manifest `calibration.<rgb>` in replay): intrinsics, extrinsics and distortion; points closer than `min_depth_m` or within `image_margin_px` of the border are not sampled.
4. **Occlusion.** Per camera and frame a depth buffer `zbuffer_width_cells` wide (aspect from the image) holds the minimum depth of the cart model plus this scan's returns, with per-point dilation radius derived from the projected voxel footprint at that depth (`ceil(max(fx, fy) * scale * zbuffer_dilate_voxels * accumulate_voxel_m / depth)`, capped at `zbuffer_max_dilate_cells` and computed via a separable 2D min-filter). This closes 1 cm voxel gaps uniformly across both the top camera (~10 mm/cell -> 1 cell) and close side cameras (~3 mm/cell -> 3 cells at 0.227 m) instead of relying on a fixed cell count. A return deeper than the buffer + `occlusion_tolerance_m` (0.03 m) is hidden from that camera. Static structure is removed by background subtraction and is not an occluder (cameras look at the cart from the portal; nothing static lies between). **Residual risk:** surfaces visible in RGB that were never observed by LiDAR (e.g., thin/grazing parts absent from the accumulated LiDAR model) are absent from the depth buffer and cannot occlude deeper returns.
5. **Camera choice** (`selection`): `nearest` (default) = smallest depth, i.e. finest pixel footprint; `centre` = smallest normalized radius from the principal point (least distortion); `weighted` = mean over all visible cameras with weights 1/depth². Surface normals are not estimated, so "best viewing angle" is not offered.
6. **Sampling and accumulation.** Frames are decoded at reduced size: JPEG at the smallest DCT scale whose width is still ≥ `sample_width_px` (2448 and 1224 px frames both decode to 612 px); lossless PNG arrays (offline replay) by integer box reduction `k = max(1, w // lossless_sample_width_px)` (default 2448 = full resolution). `sampling` picks the nearest pixel (default) or bilinear interpolation of the four surrounding pixel centres (`sample_colours`, clamp to edge, sRGB values). Decoding follows `decode_policy` (2026-12-14). With `on_demand` (default), each scan chooses the frame nearest in time per camera, and only chosen frames are decoded, on background workers when `decode_threads > 0`. A frame predicted for the next scan of a LiDAR stream starts decoding when it arrives (prefetch). A scan whose frame is still decoding is queued and coloured on a later call, so the LiDAR path never blocks; `flush_colour()` completes the queue at the end of a pass. The result equals synchronous decoding. With `on_arrival` (the previous behaviour), every frame is decoded when it arrives, and a scan uses the nearest *already decoded* frame or skips the camera and counts `decode_pending_skips`; at simulation pace this made colour depend on timing. `FrameStore.image()` / `request()` / `nearest_ready()` never block on unfinished futures. Failed decodes are marked permanently and never retried; decode counters are synchronized with a lock. Colouring exceptions in `OnlineLidarFusion.process()` / `coloured_cart_cloud()` and gateway colour relay are isolated so `v_est`, dimensions, and `bbox_portal` are always emitted with colour marked unavailable (`available: false`). Colour is accumulated per cart-frame voxel with the same keys as the geometry accumulator, with an exact observation count. `accumulation: mean` keeps the exact running mean (sRGB values, no per-observation memory). `median` (default since 2026-12-14) and `trimmed_mean` (drop `floor(trim_fraction · n)` lowest and highest per channel) keep a bounded uint8 ring of the most recent `accumulation_samples` (32) colour observations per voxel (96 B per voxel, about 2.5 MB for 18k voxels; when one scan brings more than K observations of a voxel only its last K are kept) and evaluate the per-channel estimator (`robust_colour`) only for voxels changed since the last lookup. Choice: a per-channel median over a bounded sample was chosen over chroma-distance rejection because it needs no threshold, cannot lock onto a wrong early colour, and is order-independent within the ring; it suppresses occlusion-leak and wrong-surface observations without assuming a lighting model. On pass_0007 the median observation count is 6 (p90 43); K = 64 gave the same scores as 32; the smallest observed LiDAR range per voxel is kept for the viewer's range mode. Returns seen by no camera are never coloured: the voxel keeps `count = 0` and `coloured = false`.

Live (`gateway` and `tools/run_fusion.py --live`) and gateway replay sample the same display JPEG the gateway receives (live JPEG quality 80; gateway replay re-encodes the recorded PNG with the recorded `jpeg_quality`). Offline replay (`tools/run_fusion.py --replay`) uses `rgb_colour.offline_source` (default `png`: the recorded lossless frames at `lossless_sample_width_px`; `jpeg`: the display JPEG as above); `--rgb-source png|jpeg` overrides it, `--rgb-lossless` equals `--rgb-source png`, and both are rejected with `--live`. `--set rgb_colour.<key>=<value>` overrides fusion settings for experiments. Live JPEG frames dropped by the simulator's bounded publisher are simply absent (the nearest remaining frame within the offset is used or the camera abstains). Passes without RGB streams (M1 recordings) produce no colour and identical geometry. `OnlineLidarFusion.coloured_cart_cloud()` returns the `cart_cloud()` rows with `rgb`, `count`, `coloured`, `range_m` and a summary (`available`, `voxels`, `coloured`, `coverage`, `selection`, `cameras`, decode totals, `decode_pending_skips`, `decode_errors`, `colour_errors`); the per-scan result carries `colour` (`available`, points, coloured, per-camera counts, frame offsets, `pending_skips`, `colour_s`, or `error` when unavailable).

**Gateway relay.** `Gateway.on_message` forwards current-acquisition instrument frames (entry + JPEG) into the fusion worker's queue in arrival order with the scans; the worker calls `add_frame` and serialises fusion's per-voxel output into `fusion_cloud` as `rgb_b64` (uint8 N×3), `coloured_b64` (uint8 0/1), `range_b64` (float32) and `colour` (the fusion summary), together with the acquisition identity; obsolete-epoch frames are dropped. No projection, sampling or statistics in `backend/` (`tests/architecture/test_backend_frontend_roles.py`).

**Viewer.** The 融合 page opens on the coloured fused cloud (`lidar_accum`, colour mode `rgb`); voxels without colour are drawn in the neutral `viewer.display.colors.uncoloured` grey and labelled with their count and the fusion-reported coverage. Colour mode toggle: RGB colour / by device / by range (range = fusion-reported observation range). The current-scan layer and the per-camera RGB frustum texture layers stay available but start OFF. The viewer samples no pixels and computes no colour.

**Measured 2026-12-14** (RTX 5080, Isaac Sim 6.2; details in FUSION_STATE, after round-1 review fixes): coverage of fused voxels 85.1 % (replay `pass_0004`, 2448×2048; down from 87.9 % after eliminating side-camera occlusion leakage) and 85.6 % (live, 1224×1024); colouring 6.3–7.2 ms p50, 9.7–11.6 ms p95 per scan; per-scan-period (both LiDARs) p95/max 65.2/82.4 ms offline, 74.8/83.6 ms live under Isaac load (0 periods over the 100 ms budget, 0 decode skips/errors); simulator RTF unchanged (0.153× vs 0.155× on `main`).

### Implemented fusion algorithms (code audit 2026-12-14, commit 1c909db)

This subsection lists only what the code does today. It is based on `fusion/`, `portal_core/sensors/lidar.py`, `portal_core/calibration/pinhole.py`, `config/fusion/fusion.yaml`, `evaluation/m1_lidar.py` and the tests. It is not a plan. Values are from `config/fusion/fusion.yaml` (`lidar_online`, `rgb_colour`) unless another file is named. Frames: **sensor** = LiDAR native frame; **portal** = +X along track, +Y left, +Z up, metres (`portal_core/calibration/pinhole.py` docstring); **cart** = the portal frame shifted along X by the estimated cart displacement `s(t)` (`x_cart = x_portal − s(t)`; Y and Z are unchanged; no rotation is estimated). All times are float64 simulation seconds on the shared pass clock.

Entry point: `OnlineLidarFusion.process(scan)` (`fusion/online.py`), called once per LiDAR scan (either stream) by `backend/fusion_worker.py` (live and replay) and `tools/run_fusion.py`. RGB frames enter through `OnlineLidarFusion.add_frame()`.

```mermaid
flowchart LR
  L1[lidar_left scan] --> P
  L2[lidar_right scan] --> P
  P["1 Preprocess<br/>device profile + sensor_to_portal"] --> S["1b Segment into objects<br/>ground removal + clustering<br/>→ cart cluster, other tracks"]
  S --> B["3 Background removal<br/>voxel occupancy lookup<br/>(accelerator only)"]
  B --> M["4 Motion estimate<br/>X-Z cross-correlation bootstrap<br/>then scan-to-model registration<br/>+ median velocity"]
  M -->|"per-point displacement s(t_i)"| A["5 Cart-frame accumulation<br/>voxel model, min_observations"]
  M -->|"track lost or stalled: no accumulation"| W
  A --> D["6 Robust extent p0.5..p99.5<br/>dimensions + portal bbox"]
  M --> W["7 Window displacement<br/>per t_end, mean over streams"]
  W --> D
  R["rgb_top / rgb_left / rgb_right frames"] --> F["7 Nearest-frame buffer"]
  F --> C["8 RGB colouring<br/>motion comp + projection<br/>+ z-buffer + camera rule"]
  A -->|"cart model = occluders, voxel keys"| C
  C --> V["running-mean voxel colour<br/>+ uncoloured flag"]
```

Stage 2 (dual-LiDAR merge) has no box of its own because it is not a separate step in the online path (see below).

| # | Stage | Algorithm | Inputs → outputs (frame) | Config keys (current value) | Code | Fusion level |
|---|---|---|---|---|---|---|
| 1 | Preprocessing and per-sensor transform | Device emulation: keep a uniform ring subset (native rings sorted by elevation, every k-th, k = native / `channels`) and drop returns closer than `min_range_m`. Rigid 4×4 sensor→portal transform. Axis-aligned corridor crop | Native scan (sensor frame, fields x y z ring t) → portal-frame XYZ and per-point `t` | Device values are taken in order from manifest `devices.<lidar>.hardware`, then the native variant, then `config/sensors/sensors.yaml` `lidar` (`channels` 64, `min_range_m` 0.0, `rotation_hz` 10). Transform: manifest `calibration.<lidar>.sensor_to_portal`. Corridor: `corridor_x_m` [-2.5, 2.5]; \|y\| ≤ `portal.yaml` `cart.width_y`/2 + `envelope.lateral_tolerance` (0.914/2 + 0.05 = 0.507 m); z from `corridor_z_floor_m` (-0.02) to `cart.height` + `envelope.vertical_tolerance` (0.266 + 0.05 = 0.316 m) | `portal_core/sensors/lidar.py` `resolve_lidar_devices`, `LidarProfile.kept_rings`, `select_points`, `sensor_to_portal`; `fusion/lidar/preprocessing.py` `ScanPreprocessor.process` | Data (per point, per sensor) |
| 1b | **Object segmentation** | Ground removal at the **rail top**, not the floor: measured on pass_0031 the cart body occupies z 0.00…0.28 while the sleepers and ballast under it run from −0.34 up to z = 0 with no gap, so a cut at the floor leaves the cart joined to the track bed as one 1.26 m cluster and the cart is never found. Remaining returns are grouped by 26-connectivity on a voxel grid (union-find). A cluster is the cart when it fits the measured envelope, sits over the track and, once tracked across scans, travels along the rails. Size alone is not sufficient: a quadruped standing in the corridor presents a 0.68 × 0.50 × 0.36 face that fits the envelope, because a scan sees one side. **No list of known object types is kept**: anything that is not the cart is reported as a track with an id, bounding box and velocity, so a new kind of object needs no configuration | Portal-frame returns → the cart cluster's points (+ `tracks` for everything else) | `segmentation.ground_z_m` 0.0 (the rail top), `cluster_voxel_m` 0.05, `cart_size_margin_m` 0.10, `cart_static_speed_mps` 0.03, `track_match_radius_m` 0.60 | `fusion/lidar/clustering.py` `segment` (which objects are in this scan) and `fusion/lidar/tracking.py` `CartIdentifier.track` / `.choose` (which of them is the cart); applied in `ScanPreprocessor.process` | Data |
| 2 | Dual-LiDAR merge | **Online path:** there is no explicit merge step. Each stream's scan runs through stages 1–5 on its own. The two LiDARs combine because they share one motion track and one cart-frame voxel model, and each voxel keeps the source index of the stream that first observed it. **Diagnostic path:** `merge_scans` concatenates one scan per stream in the portal frame, without motion compensation (used only by `tools/pointcloud_view.py`). Calibration is used as recorded; there is no LiDAR-to-LiDAR registration or extrinsic refinement | Online: portal-frame scans → shared cart-frame model. Diagnostic: portal-frame concatenation with source, ring and keep masks | (none beyond stage 1) | `fusion/online.py` `OnlineLidarFusion` (`_source_index`, shared `_motion` and `_accumulator`); `fusion/lidar/merge.py` `merge_scans` | Data |
| 3 | Background removal (optional, saves clustering time; it does not decide what the cart is) | Static voxel-grid background model. Every return of an empty-track pass (both LiDARs, same device profile) is quantised to voxel keys, optionally dilated by a cube of ±N voxels, and cached as `background_<hash>.npz`. Online, a corridor point is removed when its voxel key is found in the set (binary search). The model is built once and never updated online | Portal-frame corridor points → foreground points (removed points are kept for display only: `last_removed_background()`) | `background_voxel_m` 0.01, `background_dilate_voxels` 0. The empty pass is chosen with `--background <pass>` on `tools/run_fusion.py` or `python -m backend` | `fusion/lidar/background.py` `voxel_keys`, `Background.from_empty_run`, `Background.contains`; applied in `ScanPreprocessor.process` | Data |
| 4 | Motion / speed estimation | 1-D along-track (X) model with constant velocity between updates: `s(t) = s_track + v_est·(t − t_track)`. **Bootstrap** (only while the cart model is empty): binary X-Z occupancy histogram of the foreground, cross-correlated along X with the previous scan of the **same stream**, with parabolic sub-bin peak refinement; lag search bounded by `max_speed_mps`. **Tracking**: scan-to-model registration, a 1-D exhaustive search of an X correction δ around the predicted displacement that maximises the number of foreground points falling into accumulated model voxels, with parabolic refinement. The speed measurement `v_scan` is the difference of registered displacements between successive scans of the same stream (only when they are more than half a rotation period apart). `v_est` is the **median** of the last `velocity_window_scans` measurements | Foreground (portal frame) + per-point `t` + model voxel keys → `v_scan`, `v_est`, track `(t, s)`, per-point displacement `s(t_i)` (or None) | `motion_bin_m` 0.005, `motion_bin_z_m` 0.02, `max_speed_mps` 1.0, `velocity_window_scans` 5, `min_foreground_points` 200, `register_search_m` 0.05, `register_step_m` 0.0025, `register_min_hits` 100, `accumulate_voxel_m` 0.01 (registration voxel); `rotation_hz` per device | `fusion/lidar/motion.py` `MotionEstimator.estimate`, `_bootstrap`, `_profile`, `_shift`, `_register`, `_update_velocity` | Data (registration on raw returns), producing a state estimate |
| 5 | Cart-frame accumulation, track loss and stop handling | Per-point motion compensation `x_cart = x − s(t_i)` using each return's own timestamp, then a voxel-hash model: per voxel the first cart-frame point, the source stream and the number of scans that observed it (counted once per scan). Output keeps voxels seen in ≥ `min_observations` scans. **Accumulation is skipped when:** fewer than `min_foreground_points` foreground points (the bootstrap history of that stream is also reset); `v_est` not yet available; registration finds fewer than `register_min_hits` hits (track lost or cart left the corridor; the track is not advanced); \|`v_est`\| or \|`v_scan`\| < `min_accumulate_speed_mps` (stall or stop); \|δ\| > `max_accumulate_register_delta_m` (overshoot or loss of lock). In the last two cases the track still updates. These gates apply only once the model is non-empty; the first accumulation right after bootstrap is not gated | Foreground + displacement → cart-frame voxel model (`cart_cloud()` rows x y z source) | `accumulate_voxel_m` 0.01, `min_observations` 2, `min_accumulate_speed_mps` 0.05, `max_accumulate_register_delta_m` 0.02 | `fusion/lidar/accumulation.py` `CartAccumulator.add`, `cloud`, `cloud_keys`, `positions`; gating in `MotionEstimator.estimate` | Data |
| 6 | Robust dimensions and bounding box | Percentile robust extent: per axis, length/width/height = p_hi − p_lo percentile of the accumulated cart-frame cloud (after `min_observations`). Portal-frame axis-aligned bbox = cart-frame min/max shifted by the window displacement along X (no yaw or lateral offset estimated). **M1 evaluation uses the same function** on the saved `cart_cloud.npy` and compares it with the scene `clearance.cart_bbox`. It also reports `v_est` error against the planned speed inside the motion window (truth is read only there) | Cart-frame cloud → `dimensions` (cart frame); + displacement → `bbox_portal` (portal frame, `source: fusion_estimate`) | `extent_percentiles` [0.5, 99.5]; evaluation margin `motion_margin_s` (evaluation config) | `fusion/lidar/accumulation.py` `cloud_dimensions`, `cart_bbox_portal`; `OnlineLidarFusion.cart_dimensions`, `cart_bbox_portal`; `evaluation/m1_lidar.py` `fusion_section` | Feature extraction from the fused cloud (single derived output; no multi-sensor feature fusion) |
| 7 | Time alignment between streams | All RTX samples carry render-state time (see "Time base: render-state time"). **LiDAR↔LiDAR:** no clock offset or drift correction; both streams use the shared simulation clock. Per-point `t` drives motion compensation. The reported displacement is aligned to each scan window: every stream's track is projected to the scan's `t_end` (rounded to 1 µs) with constant velocity (0 if \|`v_scan`\| < `min_accumulate_speed_mps`), and the mean over streams with the same `t_end` is reported. If a stream is missing, the partial mean is used when the next window starts. Unregistered scans hold the last verified value. **RGB↔LiDAR:** nearest-frame time alignment. For each camera the buffered frame closest to the scan's mean foreground-point time is used if it lies within `max_frame_offset_s`. No interpolation. Ordering: replay sorts scans by `t_end` and frames by `sim_t`, with frames first on ties (`tools/run_fusion.py`); live uses arrival order in the gateway queue | Per-stream tracks → `displacement` per scan window; frame buffers → one frame per camera per scan | `min_accumulate_speed_mps` 0.05; `rgb_colour.max_frame_offset_s` 0.05, `rgb_colour.frame_buffer_s` 0.5 | `OnlineLidarFusion._update_window_displacement`; `fusion/rgb/colouring.py` `FrameStore.add`, `nearest`, `nearest_ready` | Data (temporal association) |
| 8 | RGB-to-LiDAR colouring | For each accumulated scan and camera: (a) **motion compensation** to frame time, `x += v_est·(t_f − t_i)`; the cart model is placed at `s(t_f)`. (b) **Projection** with the recorded intrinsics (fx, fy, cx, cy), extrinsics (pose eye/forward/right/up) and OpenCV Brown-Conrady distortion (k1 k2 p1 p2 k3; ideal pinhole when zero). Points with depth < `min_depth_m` or within `image_margin_px` of the border are rejected. (c) **z-buffer occlusion**: a coarse depth buffer holds the minimum depth of the cart model plus the scan's returns. Each point is dilated by `ceil(max(fx,fy)·scale·zbuffer_dilate_voxels·accumulate_voxel_m / depth)` cells (capped) with a separable min-filter. A point is visible if depth ≤ buffer + `occlusion_tolerance_m`. (d) **Nearest-pixel or bilinear sampling** from the frame decoded at reduced size. (e) **Camera selection rule**: `nearest` = smallest depth; `centre` = smallest normalised radius from the principal point; `weighted` = 1/depth² weighted mean. (f) **Voxel colour accumulation**: per cart-frame voxel (same keys as stage 5) running mean or bounded-sample median / trimmed mean, colour count and minimum LiDAR range from the sensor origin. **Uncoloured flag:** voxels seen by no camera keep `count = 0` and `coloured = false`; no colour is invented | Portal-frame foreground + per-point `t` + displacement + `v_est` + cart model + RGB frames → per-voxel `rgb` uint8, `count`, `coloured`, `range_m` (cart-frame voxel keys) + per-scan and cloud summaries | `enabled` true, `selection` nearest, `min_depth_m` 0.05, `image_margin_px` 2, `occlusion` true, `zbuffer_width_cells` 128, `zbuffer_dilate_voxels` 0.75, `zbuffer_max_dilate_cells` 12, `occlusion_tolerance_m` 0.03, `sample_width_px` 600, `decode_threads` 2, plus `max_frame_offset_s` and `frame_buffer_s` (stage 7) | `fusion/projection.py` `visible_in_camera`, `dilate_cells_for_depth`, `depth_buffer`; `fusion/rgb/colouring.py` `RgbColouriser.colour_scan`, `sample_colours`, `select_colours`, `VoxelColours.add` / `lookup`, `RgbColouriser.cloud_colours`; `portal_core/calibration/pinhole.py` `project_points`; `OnlineLidarFusion.coloured_cart_cloud` | Data (pixel-to-point) |
| 9 | Thermal mapping and hotspot detection (M3 T4) | Reuses stage-8 motion compensation, recorded intrinsics/extrinsics/distortion (`k1`), depth-scaled z-buffer occlusion (`fusion/projection.py`), nearest-frame time alignment within `thermal.max_frame_offset_s`, and multi-camera selection (`nearest`/`centre`/`weighted`) on radiometric frames (`png16_kelvin` 0.01 K with `raw == 0` as NaN no-data, uint16/float °C arrays, or live `radiometric` float16 grids; never palette colours). **Per-voxel stats:** bounded float32 ring of the latest `accumulation_samples` observations → lazy dirty-row `median`, `p90`, `max`, exact observation count, `observed = count >= min_observations` (NaN when unobserved), plus per-voxel stream/frame-seq/time evidence. **Hotspots:** observed voxels whose configured statistic (`p90` or `median`) exceeds `abs_threshold_c` or `t_reference_c + apparent_rise_c` (`t_reference_c` = median of observed cart voxels) are clustered by 3D connected components in cart voxel space (Chebyshev distance ≤ `cluster_gap_voxels`, filtered by `min_voxels`), emitted as `state = "candidate"`, and associated with `nominal_parts` via `portal_core.thermal.associate_part` using X relative to the stage-6 robust cart X centre. Failure-isolated like colour: exceptions still emit geometry, `v_est` and `bbox_portal` | Portal-frame foreground + per-point `t` + displacement + `v_est` + cart model + radiometric thermal frames → per-voxel `temperature` (median), `p90`, `t_max`, `observed`, `observations`, `hotspots` (`HOTSPOT_KEYS`), contract layer (`THERMAL_LAYER_KEYS`) | `thermal.enabled` true, `max_frame_offset_s` 0.017, `frame_buffer_s` 0.5, `sampling` nearest, `accumulation_samples` 32, `min_observations` 2, `hotspot.{abs_threshold_c 50.0, apparent_rise_c 12.0, statistic p90, min_voxels 12, cluster_gap_voxels 1, max_part_distance_m 0.08}` (rules of 2026-12-14, see "M3 thermal contract"), `nominal_parts` (8 design parts); projection/occlusion from `rgb_colour` | `fusion/projection.py` `visible_in_camera`, `sample_scalar`, `select_scalar`; `fusion/thermal/mapping.py` `ThermalFrameStore`, `VoxelThermal`, `robust_thermal`, `cluster_voxel_keys`, `detect_hotspots`, `ThermalMapper`; `portal_core/sensors/thermal.py` `encode_thermal_layer`, `associate_part`; `OnlineLidarFusion.add_thermal_frame`, `thermal_cart_cloud`, `thermal_layer` | Data (pixel-to-point) + feature (hotspot clusters & nominal part association) |

Notes on the table:

- **Latency budget.** `latency_budget_s` 0.1 is not enforced in `fusion/`. It is the reference that `tools/run_fusion.py` (and through its summary `evaluation/m1_lidar.py`) and `backend/fusion_worker.py` (`budget_ms`) report processing time against.
- **Colour and thermal failure isolation.** `process()`, `coloured_cart_cloud()`, `thermal_cart_cloud()` and `thermal_layer()` catch RGB/thermal exceptions and still emit geometry, `v_est` and `bbox_portal`, with `colour.available = false` / `thermal.available = false` (or `None` thermal cloud/layer).
- **Cart-frame origin.** The track starts at displacement 0 at the first foreground time after `v_est` exists. Cart-frame X is therefore relative to the cart's portal-frame position at that moment, not to a body landmark such as an axle. Stage 9 centres X for `nominal_parts` association at the midpoint of the stage-6 robust X extent (`extent_percentiles`).
- **Tests.** `tests/unit/fusion/lidar/` and `tests/unit/fusion/test_online.py` cover stages 1, 4 and 5: alignment of times after profile/corridor/background, same-stream bootstrap, per-stream rotation rate, unregistered scans, stall and register-delta freeze, abrupt stop and corridor exit, and once-per-scan voxel counting. `tests/unit/fusion/rgb/` covers stage 8 and frame selection in stage 7. `tests/unit/fusion/thermal/` (and `tests/regression/test_projection_equivalence.py` for the RGB bit-identity) covers stage 9 on deterministic synthetic data (RGB bit-identity after factoring `fusion/projection.py`, FLIR A70 `k1` distortion & PNG16 projection, occlusion, time alignment/motion compensation, robust stats, 3D hotspot clustering & part association, schema conformance, failure isolation, desktop CPU budget ≤ 3 ms/scan). `tests/unit/evaluation/test_m1_lidar.py` covers the evaluation report.

**Compute backend per stage** (updated 2026-12-14, branch `perf/fusion-vectorise`). `config/fusion/fusion.yaml` `compute.backend` selects `numpy` (default, every stage on the CPU) or `gpu`. `fusion/compute/dispatch.py` `ComputeBackend` runs a stage on NVIDIA Warp only where a GPU kernel exists and a call has at least `compute.gpu_min_points` points (2000). The device is `runtime.gpu_device`. If Warp or CUDA is unavailable, the backend falls back to NumPy and the reason is reported in the results summary `compute`. GPU results must equal the NumPy results bit for bit (`tests/unit/fusion/compute/`). Warp is not a dependency of `fusion/`: the Isaac Python only finds it when `PYTHONPATH` includes the `omni.warp.core` extension folder. torch, cupy, nvJPEG and `cv2.cuda` are not available there. The target Jetson Orin/Thor constraints are in PROJECT_SPEC "目标部署计算平台".

1. Preprocessing and transform: CPU, NumPy. x/y/z/t are taken under the device mask, without copying the structured scan.
2. Dual-LiDAR merge: CPU, NumPy (no separate step online; `merge_scans` concatenates on the CPU).
3. Background removal: CPU, NumPy (`np.searchsorted` on sorted int64 voxel keys). The empty-pass build is also on the CPU and is cached.
4. Motion estimation: registration scores all δ candidates in one array pass against a dense occupancy grid that `CartAccumulator.occupancy()` keeps up to date (`fusion.compute.numpy_kernels.registration_scores`; sorted-key fallback for very large models). **GPU when `compute.backend: gpu`** (`fusion/compute/warp_kernels.py`, identical scores). The bootstrap cross-correlation computes all lags at once from exact integer overlap sums on the CPU.
5. Cart-frame accumulation: CPU, NumPy. Arrays are kept in insertion order with a sorted key index (`searchsorted`/`insert`); there is no per-voxel Python.
6. Robust extent and bbox: CPU, NumPy (`np.percentile` over a mask selection of the voxel arrays).
7. Time alignment: CPU, pure Python and NumPy (linear scan of the frame deque, per-window mean).
8. RGB colouring: CPU, NumPy (shared projection and depth-scaled cascading ROI z-buffer in `fusion/projection.py`, selection, nearest or bilinear sampling, running mean or bounded-sample median / trimmed mean). JPEG decode runs on CPU workers (`decode_threads` 2) with PIL or OpenCV (`jpeg_decoder`); with `decode_policy: on_demand`, only the frames scans choose are decoded. A Warp projection/z-buffer prototype was not faster at current sizes (see the performance section), so stage 8 has no GPU kernel.
9. Thermal mapping and hotspot detection: CPU, NumPy (shared projection/z-buffer in `fusion/projection.py`, nearest/bilinear °C sampling, lazy float32 ring median/p90/max, vectorized `searchsorted` + Union-Find 3D connected-component clustering, nominal part association). Measured desktop CPU synthetic workload (2,500 foreground points, 18,000 occluders, 2 × 640 × 480 FLIR A70 cameras with `k1` distortion): `map_scan` p50 2.72 ms / p95 3.05 ms; warm `detect_cloud_hotspots` 1.21 ms.

GPU is otherwise used only on the simulation side (for example the `warp` LiDAR re-cast in `sim/acquisition/lidar/raycast.py`).

**Not implemented yet.** The following is checked against the code: none of these exist in `fusion/`, `portal_core/` or `evaluation/`.

| Capability | Status in code |
|---|---|
| Feature-level geometric component segmentation (wheels, bearings, axles from LiDAR/RGB; §5 step 2) | Not implemented geometrically; M3 thermal hotspots associate to configured `nominal_parts` (cart-centre-relative spheres) only |
| Decision-level fusion and alerts (§5 steps 4–5, Alert JSON) | **Thermal slice 2026-12-15, abnormal sound 2026-12-21** (see "Thermal decision and Alert JSON" and "Abnormal sound" below). Not implemented: RGB/LiDAR structural evidence, conflicting-stream handling, multi-cart tracking, a probabilistic score |
| Acoustic fusion (beamforming, spectra; §5 step 3) | **Implemented 2026-12-21** in `fusion/acoustic/`, verified on synthetic sound only (see "Abnormal sound" below) |
| Uncertainty and probabilistic filtering (Kalman or particle filter, covariance; §5 step 1 "retain uncertainty") | Not implemented. Velocity uses a sliding median and a deterministic constant-velocity prediction, with no variance and no confidence output |
| Motion degrees of freedom other than X (lateral Y, vertical Z, yaw or pitch) | Not estimated. The cart is assumed to move rigidly along X only. Characterised on synthetic motion by `evaluation/motion_robustness.py` (2026-12-15, 46 scans × 3500 points per stream): constant 0.25 m/s → velocity RMSE 0.005 m/s; ±0.08 m/s sinusoidal speed → 0.043 m/s (median window lag); ±20 mm lateral sway → fused width +0.040 m and twice the voxels; ±1° yaw → 0.016 m/s. Synthetic fixture, not simulation evidence |
| LiDAR-to-LiDAR extrinsic refinement, ICP or NDT between sensors | Not implemented. Recorded `sensor_to_portal` is trusted |
| Clock offset, jitter or drift estimation (§4 clock experiment) | Not implemented. Streams share the simulation clock; only nearest-frame selection within `max_frame_offset_s` |
| Online background update or adaptive background | Not implemented. The background is static per empty pass (cached) |
| Surface normals, view-angle camera choice, colour interpolation or inpainting across voxels | Not implemented, by design. Uncoloured voxels stay flagged (bilinear sampling interpolates only between neighbouring image pixels of an observed return) |
| Use of RGB for motion or geometry | Not implemented. RGB only colours LiDAR voxels |
| GPU kernels beyond stage 4; hardware JPEG decode | Partly implemented. `compute.backend` exists (numpy or gpu via Warp), but only stage-4 registration has a GPU kernel. Hardware JPEG decode (Jetson NVJPG through nvJPEG) is not implemented; no GPU decoder is available in the Isaac Python |
| Sparse-scan registration robustness and fallback registration | Known limitation (not implemented; user decision 2026-12-14). Stage-4 scan-to-model registration requires ≥ `register_min_hits` (100) exact 1 cm voxel hits with no continuous/ICP fallback; degrades under 16-ch thinning (vel RMSE ~212 mm/s) and loses track under 75 % random dropout |

Unverified: this audit did not re-measure accuracy or latency. The figures above come from FUSION_STATE entries, not from this audit.

### Thermal decision and Alert JSON (M4 thin slice, implemented 2026-12-15)

`fusion/decision.py` `decide()` turns the stage-9 candidate hotspots of one cart into the downstream contract (§5 step 5). It reads fusion's own outputs only: hotspots with their nominal-part association and evidence streams; no truth, labels or injected parameters (`tests/architecture/test_truth_isolation.py`; behaviour in `tests/unit/fusion/test_decision.py`). Rules are configuration (`config/fusion/fusion.yaml` `decision`, typed in `portal_core.config.schema.fusion.DecisionConfig`):

1. **Rule per component.** A hotspot whose part is `<component>_<axle>_<side>` and whose component has a rule becomes a defect `{type, component, location: axle_<axle>_<side>, confidence, evidence}` (rules: bearing → `bearing_overheat`, wheel → `wheel_overheat`, both `requires: thermal`).
2. **Abstain.** No part, an unparsable part name, a component without a rule, missing required-modality evidence, or a score below `min_score` → not reported; listed with the reason in the diagnostics sidecar. Overlapping parts are resolved by the stage-9 association rule (D8); the other containing parts stay in the sidecar as candidates.
3. **Deduplicate.** Several hotspots on the same (type, location) are one defect with the highest score; evidence is the union of their streams.
4. **Evidence.** The streams that observed the hotspot's voxels: the thermal cameras that measured them and the LiDARs that located them.
5. **Score** (`confidence` in the contract) is **not a probability**: `clip((t_stat_c − min(abs_threshold_c, t_reference_c + apparent_rise_c)) / score.full_excess_c, 0, 1)`, the apparent excess of the cluster's median statistic over the temperature its voxels had to exceed (`full_excess_c` 10 °C, a choice on placeholder temperatures).
6. **Identity and time.** `cart_id` = `decision.cart_id_format` with the pass ID and tracked cart index 0 (one cart per pass); `timestamp` = sim time of the fused state the decision is based on (scan `t_end` online, last scan of the pass in replay).

Online, every `OnlineLidarFusion.process()` result carries `alert` and `alert_diagnostics` (clean scans: `defects: []`); the gateway relays `alert` in the `fusion` event unchanged. `tools/run_fusion.py` writes the final decision of the pass, taken on the final fused cloud, as `alert.json` and `alert_diagnostics.json`. `evaluation/alert_accuracy.py` matches defects to the injected faults at (type, location) granularity (`evaluation.alert_accuracy.alert_types`) and reports TP / FP / FN, precision, recall, F1 and healthy passes with alerts. Replay of `pass_0010` (`hot_bearing` axle 1 left, +40 °C): one defect `bearing_overheat @ axle_1_left`, score 1.00, evidence `lidar_left, thermal_left, thermal_right`; TP 1, FP 0, FN 0. One pass only: the 22-pass batch2 needed for meaningful rates was lost on 2026-12-15 and must be re-recorded (FUSION_STATE).

### Abnormal sound (implemented 2026-12-21)

`fusion/acoustic/` turns the blocks of the two arrays into one level per axle end and hands loud ends to `decide()`.

1. **Per block** (0.1 s, on arrival): short-time spectra, then near-field frequency-domain delay-and-sum on a fixed line at axle height, 4–8 kHz. The result does not depend on where the cart is, so a block never waits for a scan and may arrive after it.
2. **Per result**: fusion's own cart track places the four axle ends on those lines. An end is read only while it is within `gate_m` of the array centre, and averaged over those blocks. Fewer than `min_blocks` means not measured, which is reported as such and never as quiet.
3. **Separate the ends.** A loud end leaks into what the other array and the neighbouring axle read. The four readings are solved together (non-negative) with the arrays' computed response, giving a source level in dB SPL at 1 m.
4. **Candidate** above min(`abs_threshold_db`, reference + `rise_db`), the reference being the second-quietest end, and never more than `dynamic_range_db` below the loudest.
5. **Alert** `{type: abnormal_sound, component: axle, location: axle_<n>_<side>}`. Bearing and wheel of one end are 0.06 m apart in depth and cannot be told apart, so both are listed as `part_candidates`. Score: `clip((level_db − threshold_db) / full_excess_db, 0, 1)`, not a probability.

The viewer marks an alerted axle end on the 3D cloud with a dashed ring at `nominal_cart_m`, radius `radius_m`. That place is the configured part table moved with the tracked cart, not a position measured from sound.

Each result carries `acoustic_levels` and `acoustic_coverage` (`measured`, `unmeasured`, `missing` blocks, `waiting`). The inspection waits while an array is `waiting`, then names what stayed unknown as `acoustic_missing`. The sound map and spectrum are for display and are computed only in the gateway.

**Limits.** All evidence is synthetic: free field, direct path, point sources, placeholder levels, a placeholder 8 × 8 array. The thresholds were chosen on the same assumptions as the synthesis and must be set again on recorded sound. A fault more than `dynamic_range_db` (15 dB) below a louder one is not reported. A modulated source reads up to about 4 dB low, because only 0.42 of a wheel turn passes the gate. A 5 cm error in the cart position next to an 80 dB fault produced one false alarm at the opposite end; the errors measured on recorded LiDAR were below 3 cm.

### Comparison with mature registration methods (2026-12-14)

**Purpose and setup.** To validate our custom 1-DoF along-track registration (`ours_numpy`, CPU NumPy) against mature 6-DoF LiDAR odometry/registration libraries, `evaluation/icp_benchmark.py` (`experiments/icp_comparison.yaml`) benchmarks KISS-ICP (v1.3.0) and `small_gicp` (`GICP`, `VGICP`, `PLANE_ICP`, scan-to-scan `GICP`, v1.0.1) on the same background-removed foreground streams using fixed-LiDAR ↔ moving-virtual-sensor `SE(3)` duality (`T_cart = T_icp⁻¹`, SVD polar projection onto `SO(3)`, period-anchored `SE(3)` deskewing) and the shared `CartAccumulator` (`0.01 m`, `min_observations=2`, `p0.5..p99.5`). Data: read-only `pass_0005` (M1 pass, background `pass_0004`, 99.92 % cart foreground purity) and `pass_0007` (Basler RGB reference, background `pass_0004`, 99.79 % purity). These passes predate the render-state time fix (RTX stamps 33 ms late); re-evaluated numbers on the current reference passes `pass_0008` / `pass_0009` are under "Time base: render-state time". Ground truth (`truth/cart_trajectory.csv`, `clearance.cart_bbox`, truth hit classes) is read strictly in `evaluation/`; `fusion/` is unchanged. **Desktop AMD64 CPU-only numbers** (no Isaac Sim, no GPU; not Jetson Orin/Thor measurements).

| Pass | Method | Disp RMSE / End Drift (mm) | Vel RMSE [1.5, 6.9] s (m/s) | Max \|Y\| (mm) / Yaw (°) | Reg p50 / p95 (ms) | Period p95 (ms) |
|---|---|---|---|---|---|---|
| `pass_0005` | `ours_numpy` (1-DoF) | **2.64** / +3.29 | 0.0021 | **0.00 / 0.000** | **3.00 / 6.83** | 26.27 |
| `pass_0005` | `small_gicp_map_4t` (GICP) | 4.50 / -4.86 | **0.0019** | 4.07 / 0.287 | 5.89 / 7.63 | 18.74 |
| `pass_0005` | `small_gicp_s2s_4t` (GICP s2s) | **1.36** / +0.56 | 0.0027 | 4.88 / 0.152 | 3.36 / 4.32 | **17.56** |
| `pass_0005` | `small_plane_icp_map_4t` | 13.00 / -17.14 | 0.0055 | 6.03 / 0.531 | 5.61 / 6.81 | 18.87 |
| `pass_0005` | `kiss_merged_v002_extdeskew` | 16.89 / -17.30 | 0.0071 | 5.13 / 0.335 | 18.89 / 34.02 | 43.32 |
| `pass_0007` | `ours_numpy` (1-DoF) | **2.58** / +3.02 | **0.0021** | **0.00 / 0.000** | **2.20 / 5.42** | 15.62 |
| `pass_0007` | `small_gicp_map_4t` (GICP) | 5.34 / -7.02 | 0.0027 | 4.75 / 0.340 | 6.03 / 7.21 | 10.82 |
| `pass_0007` | `small_gicp_s2s_4t` (GICP s2s) | 3.27 / -5.65 | 0.0023 | 7.26 / 0.805 | 3.27 / 4.04 | **8.17** |
| `pass_0007` | `small_plane_icp_map_4t` | 15.59 / -21.66 | 0.0063 | 3.30 / 0.240 | 6.06 / 7.40 | 11.60 |
| `pass_0007` | `kiss_merged_v002_extdeskew` | 21.87 / -25.70 | 0.0074 | 9.19 / 0.877 | 16.49 / 28.73 | 32.19 |

**Stress-test summary (`pass_0005`):**
- Moderate degradation: `ours_numpy` leads on `sparse_32ch` (`3.48 mm` disp RMSE / `3.2 mm/s` vel RMSE vs `small_gicp` `4.58 mm` / `4.9 mm/s`, KISS-ICP `86.5 mm`), `dropout_50pct` (`2.75 mm` / `3.6 mm/s` vs `small_gicp` `3.85 mm`), and `blackout_left_1s` (`2.78 mm` / `1.6 mm/s` vs `small_gicp` `5.07 mm` / `4.5 mm/s`), and stays accurate on `speed_2x_stride` (`4.29 mm` / `1.9 mm/s` vs `small_gicp` `2.09 mm` / `1.5 mm/s`).
- Severe sparsity: `ours_numpy` degrades on `sparse_16ch` (`85.8 mm` disp RMSE / `212 mm/s` vel RMSE) and loses lock on `dropout_75pct` (`FAILED`, zero lock) because stage-4 registration requires exact 1 cm voxel coincidences (`>= register_min_hits`, 100); entry partial-view velocity RMSE is also higher (`0.043` vs `0.017–0.020 m/s` for GICP). `small_gicp` GICP stays stable across all 6 stress cases (`18.2 mm` / `7.5 mm/s` on `sparse_16ch`, `5.31 mm` / `5.9 mm/s` on `dropout_75pct`).

**Conclusion and decision (2026-12-14).** With the current hardware (dual OS0-64) and nominal or moderately degraded conditions, our 1-DoF method is the most accurate along-track (`2.58–2.64 mm` disp RMSE, zero parasitic lateral/vertical/yaw drift) and fastest per scan (`2.2–3.0 ms` p50) with no extra C++ dependency. Cart width/height errors (`W -18..-21 mm`, `H -16..-26 mm`) agree across all converged methods, so they come from sensor geometry and rail subtraction and not from registration drift. `small_gicp` GICP is the strongest 6-DoF reference and handles severe sparsity. KISS-ICP is unsuitable for this fixed-sensor moving-cart setup (planar sliding drift `-17..-26 mm`, single-stream yaw up to `5.5°`, native deskew velocity jitter, and >100 ms/period at `v=0.01 m`). **User decision (2026-12-14):** keep the 1-DoF algorithm unchanged, with no sparse-robustness work and no GICP fallback now; defer Kalman filtering until decision-level alerts require velocity uncertainty; revisit if fewer-channel LiDAR or heavy point dropout appears.

**How to re-run** (isolated Python 3.12 venv outside Isaac Python, desktop CPU only; Jetson Orin/Thor ARM64 package availability and runtime are unverified):

```powershell
$env:PORTAL_SIM_RUNS_ROOT = 'E:\work\portal_sim\runs'
$env:PORTAL_SIM_OUTPUT_ROOT = (Join-Path (Get-Location).Path 'wip\icp_eval')
& 'E:\work\venvs\portal_icp_bench\Scripts\python.exe' evaluation\icp_benchmark.py `
  --cart pass_0005 --cart pass_0007 --empty pass_0004 --stress-pass pass_0005
```

### Performance budget and scaling plan (2026-12-14, desktop estimates)

**These are desktop estimates, not target numbers.** They were measured on the development desktop (AMD64 CPU, RTX 5080, Isaac Sim bundled Python 3.12, NumPy 2.3.1, Warp 1.17.0) with `tools/bench_fusion.py`, which times each stage by wrapping the component methods of one `OnlineLidarFusion` instance. Replays ran as fast as possible (`--rate 0`) unless marked paced (`--rate 1`). The deployment targets are Jetson AGX Orin and Thor (PROJECT_SPEC), and every number must be re-measured there.

**Budget.** `lidar_online.latency_budget_s` = 0.1 s per scan period, which contains two LiDAR scans (left and right) processed one after the other. Working allocation for one scan (half a period), to keep headroom for later modalities: LiDAR stages 1–7 ≤ 20 ms; RGB colouring ≤ 15 ms; thermal and acoustic fusion together ≤ 15 ms. Stage 6 is on demand (gateway every `viewer.fusion.cloud_every_scans`), so it is not charged to every scan.

Per scan, p50 / p95 in ms. Old = `main` 3c30dca (CPU NumPy with Python loops); numpy = this branch; gpu = this branch with `compute.backend: gpu`.

| Stage | pass_0005 (no RGB) old | numpy | gpu | Basler pass_0004 (3 RGB) old | numpy | gpu |
|---|---|---|---|---|---|---|
| 1 Preprocess | 4.76 / 7.11 | 3.07 / 3.55 | 2.79 / 3.21 | 4.88 / 5.79 | 2.99 / 3.49 | 3.01 / 3.48 |
| 3 Background | 0.97 / 1.24 | 0.84 / 0.96 | 0.81 / 0.94 | 0.96 / 1.25 | 0.92 / 1.08 | 0.93 / 1.09 |
| 4 Motion | 7.06 / 10.09 | 2.18 / 3.97 | 0.96 / 1.46 | 7.03 / 10.47 | 1.79 / 4.22 | 1.02 / 1.75 |
| 5 Accumulate | 2.65 / 4.68 | 0.53 / 0.64 | 0.45 / 0.58 | 2.61 / 3.67 | 0.50 / 0.70 | 0.51 / 0.75 |
| 6 Extent (on demand) | 4.47 / 10.17 | 1.04 / 1.43 | 0.90 / 1.38 | 4.44 / 7.83 | 0.93 / 1.58 | 0.95 / 1.69 |
| 7 Align | 0.02 / 0.04 | 0.01 / 0.03 | 0.01 / 0.03 | 0.01 / 0.04 | 0.01 / 0.03 | 0.01 / 0.03 |
| 8 Colour | 0.85 / 1.43 | 0.85 / 1.03 | 0.81 / 0.97 | 6.10 / 7.52 | 5.83 / 12.83 | 5.34 / 13.90 |
| Total `process()` | 17.35 / 21.70 | 7.64 / 9.82 | 5.88 / 6.94 | 22.08 / 26.72 | 12.66 / 18.32 | 10.87 / 19.78 |
| Per period (2 scans) p95 / max | 41.9 / 47.7 | 18.9 / 20.5 | 13.8 / 14.2 | 51.8 / 55.6 | 36.6 / 42.4 | 35.2 / 38.7 |

What changed and what it costs:

- **Equivalence.** Old and new produce the same voxel sets (same order and sources) and the same per-scan foreground and accumulated counts on both passes. After review round 1, the bootstrap correlation re-scores the lags that can decide the maximum with the original float32 reduction (ties included), so pass_0005 is bit-identical to `main` 3c30dca (v_est, displacement, bbox, cart cloud); before that fix v_est differed by up to 1.8e-8 m/s, and a tie could flip the bootstrap sign. The M1 report on pass_0005 is unchanged (speed RMSE 0.0021 m/s, extent 0.758 × 0.923 × 0.256 m). The gpu backend output is bit-identical to numpy. The dense registration grid is used only while every Y/Z voxel index fits the packed 16-bit key field; otherwise the packed-key lookup runs, so very small voxel sizes give identical results.
- **Stage 4 on GPU.** Measured on the 131 registration calls of pass_0005 with a precomputed grid: numpy 0.07 / 0.33 / 1.41 / 7.7 / 25.6 ms at 100 / 1k / 3k / 10k / 30k foreground points; Warp is about 0.59 ms flat up to 3k, 0.72 ms at 10k and 1.05 ms at 30k. That gives a crossover around 1.5k–2k points, hence `gpu_min_points` 2000. The first launch costs about 65 ms, so the backend warms up at construction. A runtime GPU failure (launch, allocation or synchronisation) is caught per call: that call is recomputed on NumPy with the same result, the failure is counted and logged, and after `compute.gpu_max_failures` (3) the session stays on NumPy (`compute` in the results summary reports failures and the reason).
- **Stage 8.** With `on_demand`, the Basler pass decoded 324 of 462 frames (285 prefetched) instead of all 462, cutting decode CPU from 3.17 s to 2.24 s per pass (about 6.5–7 ms per 2448 × 2048 frame decoded at 1/4 scale). The coloured cloud is identical to synchronous decoding: coverage 85.14 %, all rgb, count and range equal. The old `on_arrival` path, paced at simulation rate, skipped 3 pending frames and differed (coverage 84.84 %, 1150 voxels with other colours). Cost: when a frame is still decoding, the scan is deferred (25–36 of 134 scans) and the next call colours two scans. Colour p50 is unchanged (5.7–6.3 ms), but p95 rises from 7.1 to 12.6–13.9 ms (paced per-period p95 32 → 38 ms). The colour math excluding decode is about 6.4 ms per scan for three cameras; projection plus z-buffer is about 1.1 ms per camera. Deferred work is bounded: at most `max_pending_scans` (8) scans wait for decodes; beyond that the oldest scan is accounted without colour (ranges only, `dropped_overflow`). A frame evicted from the `frame_buffer_s` window is never decoded or cached again; scans that chose it abstain for that camera (`evicted_frames`). Queued scans also complete without a new accumulated scan (stationary tail, `coloured_cart_cloud()`), and the gateway worker polls every `pending_poll_s` (0.05 s) while colour work is pending and publishes a cloud-only update for the same acquisition. On an acquisition reset, pending colour work is dropped and counted (`dropped_reset`), never applied to the next epoch. Pass totals (`per_camera`, `coloured_points`, `scans_accounted`) include scans completed by the final flush, and `tools/run_fusion.py` includes the flush in its wall time (`final_flush`).
- **Not adopted, as measured.** A Warp projection/z-buffer prototype ran in 0.95 ms vs 1.07 ms per camera with no visibility mismatches, so it is transfer-bound at about 14k occluders and 3.6k points. `stable_count` 3 / 5 / 10 saved about 3 % of colour math but changed colours (mean |ΔRGB| 5.2 / 3.6 / 2.0, p95 30 / 23 / 14) because occluder projection dominates, so it stays 0. The OpenCV decoder was 17 % faster per frame in isolation with identical pixels, but gave no gain in the full replay (2.31 s vs 2.24 s), so `pil` stays the default.

**Per-sensor cost model** (for adding sensors; slopes are desktop estimates):

| Sensor | Cost drivers | Current desktop figure | Scaling |
|---|---|---|---|
| LiDAR (per scan) | Native points (64 × 1024 at 10 Hz) for stage 1; foreground points N_fg (~3–5k) for stages 3–5; model voxels (~21k) for stage 6 | p50 ≈ 6.8 ms numpy / 5.1 ms gpu per scan (pass_0005, `process()` minus colour; stage 6 extra) | Stage 1 linear in native points. Stage 4 linear in N_fg × 41 δ candidates (numpy) or flat on GPU. A second LiDAR pair would add the same again per scan |
| RGB camera (per scan) | One reduced decode per used frame (~6.5 ms CPU, on workers) + projection/z-buffer of model voxels + scan points (~1.1 ms) + sampling | ≈ 2 ms per camera in the scan path + decode on workers | Linear in cameras and model voxels. Decode is linear in frames used (~1–2 per camera per period), not frames received |
| Thermal (2 × 640 × 480 at 30 Hz, T4 implemented; synthetic-verified) | Shared projection/z-buffer (`fusion/projection.py`) on float32 °C arrays + lazy ring median/p90/max + 3D hotspot clustering | Synthetic desktop CPU (2,500 fg pts, 18k occluders, 2 cameras w/ `k1`): `map_scan` p50 2.72 ms / p95 3.05 ms; warm `detect_cloud_hotspots` 1.21 ms (within ≤ 3 ms/scan target; recorded runs & Jetson pending) | Linear in cameras and occluder voxels (exact depth/ROI pruning skips far-side occluded work) |
| Acoustic (2 × 64 mic, 50 kHz delivered) | Frequency-domain delay-and-sum per 0.1 s block: mics × band bins × points on one line | About 5.5 ms per block and array; level update p50 0.7 ms, p95 6.7 ms, max 29 ms (desktop CPU, one recorded pass with synthetic sound, 2026-12-21) | Linear in mics, bins and points |

**Live vs dataset profile.** The dataset profile records 2448 × 2048 RGB; the live profile streams 1224 × 1024 JPEG (quality 80). Both decode to about 612 px wide (`sample_width_px` 600), so the colour math is the same; decode per frame should be cheaper live (fewer coded bytes), but this was not re-measured in this round. Earlier live measurements are in FUSION_STATE (colour 6.3–7.2 ms p50). The LiDAR stages do not depend on the profile.

**Backend selection.** Keep `numpy` where Warp is not installed or the GPU is shared with the simulator. Use `gpu` when stage 4 dominates and foreground scans exceed `gpu_min_points`. Keep `decode_policy: on_demand`; use `on_arrival` only when tail latency matters more than decode CPU and colour determinism. Re-measure `gpu_min_points` per platform.

**Re-verify on Orin / Thor.** Every number above; the `gpu_min_points` crossover (unified memory removes the PCIe copy, so GPU projection/z-buffer may start to help); Warp availability and version under each JetPack (assumed from Warp's aarch64 Linux packages, unverified); `decode_threads` against the ARM core count; a hardware JPEG decode path (NVJPG through nvJPEG, not implemented, unverified); thermal and acoustic budgets once implemented; and GPU contention: on the desktop the simulator shares the GPU; the deployed portal runs no simulator.

### Simulation speed (sim side, 2026-12-14, desktop estimates)

**Desktop estimates only** (RTX 5080, Isaac Sim 6.2, 7.75 sim s pass, 60 Hz timeline, 2 LiDARs at 10 Hz, 3 Basler RGB at 20 Hz; Jetson Orin/Thor not measured). RTF = sim time / wall time (dataset: whole pass loop; live: update + RGB check, the definition `main` records, with the whole-step value in brackets). Every manifest now carries `capture_diagnostics.loop_timing` (ms per update: `app_update`, LiDAR writer callbacks, return processing per scan, RGB callbacks, pose, presentation grab, other); live passes add `realtime_factor_step_wall` (whole loop steps; the older `realtime_factor` counts only update + RGB check).

| ms per update | dataset 2448 × 2048, `main` | dataset, this change | live 1224 × 1024 + gateway, `main` | live, this change |
|---|---|---|---|---|
| Wall per update | 171 | 156 | 105 (update + RGB check) | 82 (same basis; 83 whole step) |
| RTX render + engine (all products) | ~82 | 141¹ | ~49 | 78¹ |
| LiDAR writer callbacks on the loop | ~79 (objId parse ~40 ms/scan, return processing incl. Warp re-cast) | 0.6 | ~52 | 0.8 |
| RGB writer callbacks | 4–7 | 13 | 2.5 | 2.6 |
| Presentation grab / pose / other | < 1 | < 1 | 1.5 | 1.6 |
| **RTF** | **0.097** | **0.106** | **0.158** | **0.202** (0.198 whole-step) |

¹ Return processing now runs on the scan worker during rendering; the Warp re-cast and RTX compete for the GPU, so render time absorbs part of it (dataset: GPU-bound). Frames 154/154 per camera and scans 67/67 per LiDAR in every run; CPU load 28–44 % (other workers' CPU jobs ran during some runs).

Implemented (recorded data unchanged; deterministic tests):

- **Object-ID decode.** The writer callback parsed every 16-byte object ID with a Python loop (~40 ms per scan). `sim/lidar_returns.object_id_words` keeps the raw 64-bit words, and `StableIdTable` resolves all returns with one `searchsorted` against the few hundred registered stable IDs. 3DGS hits carry per-primitive IDs, about 10⁴ distinct per scan, so per-ID Python lookups or sorting per-point IDs are slower. Parsing drops to 0.3 ms per scan. Equal to `parse_object_ids` + `dict.get` on synthetic buffers, including low-word collisions.
- **Scan worker** (`capture.lidar.processing_queue`, default 4): return processing and live publishing run on one FIFO thread; same points, paths and random-number use as inline (test); bounded queue blocks, never drops; drained before the live channel closes and before scans are written.
- **Loop timing** in the manifest (above).

- **Renderer settings for per-sensor tick rates** (`sim/runtime.MULTITICK_ARGS`). `/rtx/hydra/supportMultiTickRate` and `/rtx/rendering/perSensorTickTlas` are set by `apps/isaacsim.exp.base.kit` but not by `apps/isaacsim.exp.base.python.kit`, the app `SimulationApp` runs on. Without them the renderer ignores a camera's tick rate and says nothing: the two thermal cameras configured for 30 Hz delivered a frame on **120 of 120** updates, and on **60 of 120** with the settings, for **−6.11 ms/step** (measured 2026-12-19 on the real stage with the timeline played). `DeliveryGate` discards the surplus frames, so no recorded sample changes and only speed is lost. `start_app` passes both through SimulationApp's `extra_args` (raw setting paths are not accepted in `launch_config`); `tests/unit/sim/test_runtime.py` checks them. The scheduler reads simulation time from the `/ExternalSimulationTime` Fabric prim, which only the physics callback advances, so a tick is honoured only while the timeline is playing.

- **Kit's default headless Viewport, switched off** (`sim/runtime.start_app`, `disable_viewport_updates`, 2026-12-20). Headless Kit creates an active 1280x720 Viewport and renders the stage through it once per app update, on top of the configured sensors. Nothing here reads it: every instrument and the presentation camera owns a Replicator render product. `SimulationApp` applies the key only when `headless` (`simulation_app.py:350`), so the GUI keeps its viewport. It is a `DEFAULT_LAUNCHER_CONFIG` key, so unlike `MULTITICK_ARGS` it goes in `launch_config`. Measured in isolation on the real stage (3 RGB cameras at the configured 20 Hz tick, writers attached, timeline played): renders per update **2.000 -> 0.975**, the configured 3 x 20/60, for **-8.3 ms/step** (32.95 -> 24.63).
  **On a full capture pass it gains no RTF and costs p95** (two passes each): `render_and_engine` 106.26 -> 100.86 ms/update and step p50 162.35 -> 154.76 ms, but **RTF stays at 0.111** and **step p95 rises 213.82 -> 257.94 ms**. That pass is bound by LiDAR return processing (`lidar.returns` ~122 ms p50 against ~145 ms of `app_update`), so the loop cannot use the freed GPU time, and the return work bunches up (`returns.gs_returns` p95 +21 ms, `raycast.static` +14 ms, `lidar.returns` +21 ms, all together). The two groups do not overlap on any of those rows (run-to-run noise ~1.6 %). No side effects: RGB 134/134 and thermal 201/201 with 0 missing, both LiDARs 67 scans with 0 empty outputs and no rings without returns, 0 blank frames with sampled mean and std within 0.3 %. **[USER 2026-12-20] kept it despite the p95 regression**, because nothing should be rendered that nothing reads, and the GUI is not affected.

Tried and rejected: **per-camera render tick by toggling `HydraTexture.set_updates_enabled`** (render a camera only on updates whose frame it keeps). With it every camera delivered 0 of 154 frames (the writer did not fire) and toggling cost ~127 ms per update. Removed. The scheduling logic was correct in tests; the mechanism is not usable.

Re-run determinism: two Isaac runs of the same code differ byte-for-byte in LiDAR points (RTX output), so equality of the processing is proven by the unit tests; across runs the statistics agree (67 scans, ~127.1 k points per scan, median range 2.462–2.463 m).

**Cost model** (dataset runs with the scan worker): 2 LiDARs + engine ≈ 25 ms per update (RTF 0.62 without cameras); each camera rendered on every update ≈ 5.3 ms + 7.5 ms per megapixel (3 × 612 × 512: +22.7 ms; 3 × 2448 × 2048: +129 ms); the presentation camera (1280 × 720) ≈ 12 ms; this predicts the live run within 3 %. Projected for 2 thermal (640 × 480, RGB + semantic, rendered every update) ≈ +15 ms per update (+ semantic annotator, unmeasured) → dataset ≈ 0.098, live ≈ 0.17. Acoustic adds no render product: source poses are read per update (< 0.1 ms) and signals are synthesised outside the loop. Real time is not reachable on one GPU with this fidelity; the floor is the RTX LiDAR at every 60 Hz update.

For a user decision (not implemented; they change data semantics, hardware or the viewer):

| Option | Estimated gain (desktop) | Trade-off |
|---|---|---|
| RGB camera tick rate via RTX multi-tick, **landed 2026-12-19 at 20 Hz** (`sensors.rgb.render_mode: rtx_multitick`, `sim/acquisition/rgb.py`) | **measured on a full pass: RTF 0.0804 -> 0.1101 (+37 %), step p50 187.16 -> 164.41 ms (-12 %), p95 282.94 -> 215.78 ms (-24 %)** | No loss of fidelity: `rgb.callback` fell from 1395 to 465 calls per pass (3 cameras x 465 -> 3 x 155), because the renders that `DeliveryGate` discarded as `same_slot` (248 of 465 per camera) are no longer rendered or read back. Frames kept per camera 134/134, 0 missing, 0 `same_slot`; sampled image mean and std within 1 % of the 23 Hz pass, 0 blank; fusion RGB colour coverage 0.8558 -> 0.8511 with an identical alert (bearing_overheat axle_1_left, confidence 1.0). The frame interval is a constant 0.0500 s; 23 Hz on a 60 Hz timeline gave 0.0333-0.0500 s. [USER 2026-12-19] chose 20 Hz: it is below the 23 fps Basler maximum, divides both the 60 Hz timeline and the 10 Hz LiDAR, and matches external-trigger practice on the real cameras |
| Presentation camera only while the viewer shows the Sim view (viewer → gateway → sim control) | **measured −11 ms/step** (8.54 → 19.58 attached), close to the earlier −12 ms estimate | Viewer/gateway change; presentation stream pauses in other views. **Do not implement it by attaching/detaching the annotator per frame**: measured 2026-12-19 at **87.33 ms/step**, 4.5× *worse* than leaving it attached, because re-attaching rebuilds the pipeline (`wip/explore/presentation_ondemand.py`). A gain has to come from not creating the render product while the view is hidden, not from toggling it per frame |
| Lower timeline rate (e.g. 30 Hz) | ~half the renders | LiDAR per-step rotation and point timing granularity change |
| Live render quality profile (DLSS, reflections, indirect light) | unmeasured | Live RGB pixels change (recorded live passes too) |
| Warp re-cast on a second GPU / precomputed 3DGS replacement | dataset render contention (up to ~60 ms) | Hardware, or an offline step |
| Lower LiDAR resolution or rate | proportional | Changes the instrument model |

### Profiler (timeline and end-to-end latency, implemented 2026-12-16)

User decision 2026-12-16: a profiler (output under `wip/`) answers where each update's time goes and how long data takes from the simulator to the browser (live stutter and latency: per-update timeline; throughput and RTF: summaries and A/B comparison). Browser-side display timing (P4) is not implemented. **Superseded 2026-12-19 (user): it records by default** (`ProfilingConfig.enabled = True`), so every live run is measured without being asked for; it was opt-in, default off, until then.

- **Enable.** On by default. Turn it off for one process with `--no-profile` on `python -m backend`, the viewer's 性能记录 switch, or `PORTAL_SIM_PROFILING_ENABLED=0` (`runtime.profiling`, `ProfilingConfig`); `--profile` on `sim/capture.py`, `sim/live.py` and `python -m backend` is kept, and now only re-asserts the default. A profiling gateway passes its session to the simulator it launches from the viewer (`PORTAL_SIM_PROFILING_ENABLED` / `PORTAL_SIM_PROFILING_SESSION` in the child environment), so both processes write into one session. Environment booleans are parsed strictly (`1/true/yes/on`, `0/false/no/off`); before this change the runtime environment loader converted with `type(default)(value)`, which would have read `'0'` as true.
- **Recording** (`portal_core/profiling/recorder.py`). One profiler per process: spans (Chrome trace `X`), latencies (`C`, cat `latency`, `{ms}`), counters (`C`: `gpu<i>` memory/utilisation from one long-running `nvidia-smi -lms` child, `process` CPU %/RSS/threads via psutil, queue depths) and marks (`i`). A bounded ring (`capacity_events`) is flushed every `flush_interval_s`, at each pass end and at close to `<output_dir>/<session>/<process>-<pid>-<seq>.trace.json`; a killed process loses at most one interval. Timestamps are `perf_counter_ns` anchored once to `time_ns` and written as absolute Unix µs, so processes on one machine align without a clock exchange. Each chunk records the measured span cost (`span_overhead_ns`), dropped events and sampler status. Disabled, the module profiler is a `NullProfiler` (one shared no-op span; no thread, no file).
- **Span names.** Simulator: `step` (cat `sim`, one per timeline update, `sim_t` after it; `phase: mission` on the updates while the robot is out, since 2026-12-23: before that they were `mission_step` without `sim_t`, which the readers still accept) containing `pose`, `app_update` (RTX render of all products + writer callbacks `lidar.callback`, `rgb.callback`, `thermal.callback`), `capture_check`, `presentation.grab`; worker threads `lidar.queue_wait`, `lidar.returns`, `lidar.publish`, `rgb.jpeg_encode`, `rgb.png_backpressure`, `thermal.backpressure`, `thermal.synth`, `thermal.write`, `thermal.preview`, `presentation.jpeg`; live loop `control`, `pace_wait`, `status.publish`, `still_render`, `pass.write`; marks `pass_start` / `pass_end` (`pass_id`); a robot sent after the pass belongs to it, so the pass's window runs on over the mission updates that follow `pass_end` (`analysis.pass_windows`). Gateway: `gw.message.<kind>`, `gw.lock_wait`, `fusion.queue_wait.<kind>`, `fusion.process`, `fusion.cloud`, `fusion.add_frame`, `fusion.new_epoch`, `sse.queue.<event>` (time in the browser queue), `sse.write.<event>`, `replay.prepare_wait`.
- **End-to-end latency** (wall clock, same machine). Origins are the simulator's own stamps: scans and status `published_wall`, frames `rendered_wall` (RGB and presentation: after the render; thermal: after synthesis, the existing contract field). Names: `<origin>_to_gateway` (e.g. `scan.publish_to_gateway`, `frame.rgb.render_to_gateway`; frames also `frame.<kind>.publish_to_gateway`, transport only), `scan.publish_to_fusion_result`, and `<origin>_to_sse` at the SSE write (`scan.publish_to_sse`, `frame.presentation.render_to_sse`, `fusion.scan_publish_to_sse`; derived events add `.<event>`). Browser decode and paint are not included. **Segments (user 2026-12-16, 性能 page shows one row per data path):** every message carries its stamps (start, published, received; the hub adds queued) and the SSE writer records `seg.<path>.sim` (published − start: encoding / thermal preview in the simulator; frames only), `.transport` (received − published), `.gateway` (queued − received: queueing, fusion, processing), `.push` (written − queued) and `.total`, for `profile_live.LATENCY_PATHS` (presentation, rgb, thermal, fusion, fusion_cloud, scan, status); per message the segments add up to the total. `profile_live.latency_segments` turns statistics into table rows (the gateway's `profile` event and the history detail carry them); recordings made before segments existed get rows estimated by subtracting the cumulative p50 / p95 (`estimated`, shown 估算). Segment colours: `viewer.profile_panel.segment_colors`.
- **Report** (`tools/profile_report.py`, pure analysis in `portal_core/profiling/analysis.py`). `<session> [--pass P] [--compare <session> [--compare-pass P2]]` writes `report.md`, `summary.json` and `merged.trace.json` (all processes, for Perfetto). The simulator section gives RTF (sim time over wall from the first to the last step, and over summed step wall), step p50/p95/max, the mean inclusive time per span inside a step, unaccounted loop time and the slowest updates with their largest parts; the pass (`summary.sim`) and the robot's mission (`summary.mission`, its own section) are reported apart. With `--pass` the profiler's mean `app_update` is checked against that pass's `capture_diagnostics.loop_timing` (unchanged; recorded independently).
- **Viewer 性能 page (F1–F3, implemented 2026-12-16).** User decision: a separate page, 5 s window (`viewer.profile_panel`). Statistics are computed by the profiled processes, never by the viewer: `portal_core/profiling/live_stats.py` `LiveStats` is a profiler listener keeping the last `window_s` of updates (each `step` folded into `STACK_KEYS`: `render` = `app_update` minus the nested writer callbacks, `lidar.callback`, `rgb.callback`, `thermal.callback`, `capture_check`, `pose`, `presentation.grab`, `other` = step time no span covers), other spans, latencies and counters. The simulator adds a snapshot to its status at `publish_hz` (`status.profile`); the gateway strips it from the status it forwards, keeps the latest, and at `publish_hz` pushes a `profile` event `{recording, session, output, window_s, wall, gateway: <its snapshot>, sim: <latest simulator snapshot, received_age_s>}` (none when neither process profiles; a simulator snapshot older than `window_s + stale_after_s` is dropped). `frontend/logic/perf_logic.js` only lays out the stacked per-update chart (bar width = the update's wall time, so the chart reads as a timeline) and classifies values against `step_warn_p95_ms` / `latency_warn_p95_ms`. The page subscribes to the fusion page's streams, so measured browser delivery matches normal use. **性能记录** in the launch panel (`sim/live_options` option `profile`, default = `runtime.profiling.enabled`): on starts a gateway session if none runs (closed again when the simulator exits) and the simulator joins it; off sets `PORTAL_SIM_PROFILING_ENABLED=0` for the simulator. Verified without Isaac: page with a stand-in simulator replaying the recorded `p3_live_check` events (`wip/explore/fake_sim_profile.py`, screenshots via `wip/explore/cdp_screenshot.py`), and the 性能记录 on/off path with a stand-in `python.bat`. A live Isaac run with the page open is not yet verified.
- **性能 page history (B2, implemented 2026-12-16).** User decision: saved sessions are viewable in the page (「历史记录」); finer splitting of 渲染与引擎 (Kit internal profiler) was declined for now. `backend/profile_history.py` `ProfileHistory` reads `runtime.profiling.output_dir` read-only (session names validated, resolved inside the directory; sessions cached by chunk names, sizes and mtimes so a session still recording reloads; the list keeps one row per session, so only new sessions are read again) and serves `GET /api/profiles` (sessions newest first, processes, passes with duration), `/api/profiles/detail?session=&pass=` (`profile_analysis.pass_detail`: the pass summary plus the full per-update series split into `STACK_KEYS` with the same `step_stack` as the live page; no pass = whole session), `/api/profiles/compare?a=&a_pass=&b=&b_pass=` (`profile_analysis.compare`, Δ = B − A) and `/api/profiles/trace?session=&pass=` (merged trace limited to the pass window, as a download for Perfetto). The viewer draws the pass and its robot mission to the last update, the mission on a light band, with each phase's speed in the title and the mission's step p50/p95 beside the pass's (2026-12-23; until then the robot's updates were not `step` spans and the page showed nothing for them; wheel zoom, drag pan, double-click reset; clicking a slowest update zooms to it), the composition, the slowest updates, latency and span tables, and the comparison (20 largest differences, expandable). Verified with the saved session `20261216_191316` (pass_0028 / pass_0029) on a replay gateway (headless Chrome over DevTools, `wip/explore/perf_history.png`).
- **Recordings unchanged.** Recorded data and `loop_timing` do not depend on the profiler; manifests gain only `resolved_config.runtime.profiling` (the effective settings).
- **Verified 2026-12-16** (desktop RTX 5080, machine-specific): replay of pass_0019 through a profiling gateway (`wip/data/profiles/p2_replay_check/`); live session `p3_live_check` with two passes after a reset (pass_0026, pass_0027, `hot_bearing:1:left:40`). Cross-check app_update: 146.983 vs 147.011 ms (pass_0026) and 133.738 vs 133.766 ms (pass_0027), 0.02 %. Unaccounted loop time 0.19 ms per update. Measured span cost 2.6–3.0 µs; about 36 events per update, i.e. ≈ 0.1 ms of a ≈ 155 ms update (≈ 0.06 %).

## 6. Evaluation principles

The stages, their exit evidence and their order are in
[PROJECT_STRUCTURE.md §4](PROJECT_STRUCTURE.md#4-implementation-order); the status of each is in FUSION_STATE.

Use held-out pass IDs for evaluation. Compare single-modality baselines with fused decisions on the same runs. Score only observable defects and report excluded cases. Simulation validates the pipeline under its signal assumptions. Recheck optics, thermal response, interference and acoustic reflections with physical recordings.

### Offline voxel colour accuracy evaluation

`tools/export_colour_reference.py --output <reference.npz>` exports the frozen cart's transformed triangles, face material bindings, UVs and textures using CPU OpenUSD (`pxr`), without starting Isaac Sim. `evaluation/colour_accuracy.py --run <recording> --fusion <fusion_online_replay_x0> --reference <reference.npz> --output-root <isolated-output>` reads truth only inside `evaluation/` and writes JSON plus an HTML report with per-part error bars. NumPy, SciPy and Pillow suffice for evaluation; OpenUSD is needed only for the asset export. The reference asset hash must match the recording, and defect overrides are rejected.

The reference represents **USD diffuse albedo**, including existing baked texture shading, **not lit camera appearance**. Recover the fused cart frame's arbitrary X origin from `truth/cart_trajectory.csv` at the first accumulated scan: `truth_x(track_t) - track_displacement`. Subtract that constant from exported voxel X, leaving Y/Z unchanged, then find the exact nearest nondegenerate mesh triangle and interpolate its UV. Constant materials are linear RGB; sRGB textures are bilinearly sampled in linear light. No ICP, colour fitting or subsequent trajectory correction hides motion drift. This protocol assumes the current translation-only, undeformed cart; nearest-surface association can be ambiguous at edges and adjacent parts.

`evaluation.colour_accuracy` in `config/fusion/evaluation.yaml` is typed, validated and hashed. Default choices: surface-distance gate 0.03 m; gross per-voxel sRGB RMSE >60 on the 0–255 scale; gross linear-RGB direction angle >20°; angular scoring excludes either linear RGB vector with norm <0.01. Report aggregate RGB RMSE over channels/voxels and mean angular error, their gross fractions, scored counts and dark exclusions. The angular metric is invariant to scalar linear exposure, but not coloured lighting, specularity or tone mapping; a high raw error alone is not proof of wrong camera association. Thresholds are provisional diagnostic choices, not acceptance limits.

Every exported voxel receives equal weight. Coverage is coloured/exported voxels (not physical surface completeness); matched coverage is coloured-and-matched/matched. Errors exclude uncoloured and geometrically unmatched voxels, which remain counted separately. Reports include all 61 full mesh prim paths, including zero-support parts, and nearest-part assignments for unmatched voxels. Camera contributions are selected **observation** counts from replay scan results, not unique voxel counts; per-part/voxel camera attribution is unavailable in the existing fusion export. Weighted selection reports its winning camera, not mixture weights.

**Re-baseline and colour-quality items (2026-12-14, canonical Basler `runs/pass_0007`, background `runs/pass_0004`, `--rate 0`, CPU only).** Old baselines in deleted worker directories no longer exist; the reference is the same export (asset SHA256 `761ebe05c40cb282…`). All rows: 17,772 exported voxels, 15,269 coloured (coverage 85.916 %), 15,263 scored, 39 unmatched; no option changes coverage because they only change the colour of already visible returns. Colour ms = per-scan stage-8 time in `results.json` (desktop, noisy: identical configurations varied by about ±1.5 ms p50 and ±4 ms p95 between runs while another worker used the GPU). Per period p95 / max is the whole `process()` for both LiDARs against the 100 ms budget; 0 periods over budget in every run.

| Configuration | RGB RMSE | Gross RGB >60 | Chroma angle | Gross angle >20° | Colour ms p50 / p95 | Per period p95 / max |
|---|---|---|---|---|---|---|
| Baseline main `01ecc81`, display JPEG (main default replay) | 47.046 | 15.187 % | 5.052° | 6.054 % | 6.46 / 13.14 | 38.2 / 46.4 |
| Baseline main, `--rgb-lossless` (PNG at 612 px, old protocol) | 46.981 | 15.128 % | 4.992° | 6.001 % | 5.89 / 18.49 | 37.6 / 56.0 |
| 1 PNG, width 300 / 600 / 1224 / 2448 | 46.850 / 46.981 / 47.095 / 47.123 | 15.207 / 15.128 / 15.023 / 15.043 % | 5.036 / 4.992 / 4.994 / 4.977° | 6.106 / 6.001 / 6.035 / 6.009 % | 6.65–6.98 / 11.5–17.3 | 33.4–44.7 / 44.9–51.8 |
| 2 Bilinear (JPEG) | 46.888 | 15.194 % | 5.061° | 6.113 % | 6.77 / 12.94 | 39.9 / 45.4 |
| 3 Median K 32 (JPEG; live default) | 46.887 | 13.235 % | 4.604° | 4.436 % | 7.54 / 13.04 | 43.7 / 48.9 |
| 3 Median K 64 (JPEG) | 46.831 | 13.195 % | 4.619° | 4.495 % | 6.79 / 14.28 | 40.3 / 68.2 |
| 3 Trimmed mean 0.25 (JPEG) | 46.635 | 13.890 % | 4.718° | 5.019 % | 7.05 / 13.64 | 38.4 / 42.3 |
| 1+3 PNG 600 + median | 46.822 | 13.176 % | 4.539° | 4.396 % | 6.31 / 17.28 | 37.4 / 53.9 |
| 1+2+3 PNG 600 + bilinear + median | 46.617 | 13.307 % | 4.568° | 4.527 % | 8.02 / 23.62 | 51.5 / 67.8 |
| 1+2+3 PNG 2448 + bilinear + median | 46.980 | 13.025 % | 4.503° | 4.253 % | 7.20 / 13.37 | 30.4 / 56.9 |
| **1+3 PNG 2448 + nearest + median (shipped offline default)** | **47.031** | **13.012 %** | **4.503°** | **4.246 %** | 7.13 / 11.76 (rerun 8.94 / 15.20) | 34.9 / 41.5 (rerun 46.2 / 62.9) |

Reading: item 1 (lossless source and its width) and item 2 (bilinear) are neutral on this pass (all changes ≤ 0.3 RMSE, ≤ 0.2 percentage points); reduced-width box averaging already low-pass filters the texture, and a 1 cm voxel spans 5–60 full-resolution pixels, so one sample per return is noise-limited either way. Item 3 is the only clear gain: median removes about 13 % of gross RGB voxels and 30 % of gross-angle voxels (most on the four wheel profiles: gross angle 8.8–16.0 % → 4.9–9.9 %). Aggregate RMSE hardly moves because it is dominated by lit appearance vs diffuse-albedo bias (for example `bolster_web_0` RMSE ≈ 60 with 0 % gross angle), which no accumulation choice can remove. Defaults: `offline_source: png`, `lossless_sample_width_px: 2448`, `sampling: nearest`, `accumulation: median`, `accumulation_samples: 32`. Cost: sample insertion +0.3 ms per scan; a robust lookup of all 18k voxels takes 20 ms once and 3 ms incrementally (dirty rows only), off the per-scan path (end of pass, gateway cloud publish at `cloud_max_hz`). Live has not been re-measured with the median default (no Isaac Sim run in this round).

Reproduce with local `3c30dca` fusion: `tools/run_fusion.py --replay <recording> --background E:/work/portal_sim/runs/pass_0004 --rate 0 --rgb-lossless --quiet --output-root <isolated-output>`, then evaluate. Lossless PNG replay avoids asynchronous JPEG decode readiness; it remains a reduced-width sampling baseline under unchanged `config/fusion/fusion.yaml`. Reports hash inputs, reference asset/textures, evaluation config and algorithm sources, and preserve resolved fusion settings. Windows installation-only OpenUSD can be loaded by adding the installed `omni.usd.libs-*/` directory to `PYTHONPATH` and its `bin/` through `os.add_dll_directory` before invoking the exporter; no `SimulationApp` is needed. Baseline recording paths, scores and validation are in the 2026-12-14 colour-accuracy entry in FUSION_STATE. Since `feat/colour-quality` the plain `--replay` already uses the lossless PNG (`offline_source: png`); add `--rgb-source jpeg` to reproduce the display-JPEG baseline and `--set rgb_colour.<key>=<value>` for the variants above.

## 7. Interactive Web Viewer

The Viewer and Fusion Lab are core deliverables. The frontend stays independent of Isaac Sim and the analysis
pipeline stays callable without a browser.

Implemented and described below as built: the live viewer (V1), replay with seek and prefetch (V2a), the
render-state time base, and the eight pages of 2026-12-22 (过车, 机器狗, 结果, 融合, 传感器, 历史巡检, 性能, 新建巡检).
**Design intent, not built:** the workspaces of the operator-workflow table below, such as Fusion Lab, Calibration and
Experiments.

```mermaid
flowchart TD
    A[Single headless simulation owner] --> B[Recorded pass and index]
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
- **Live.** Use actual Headless Isaac Sim frames. Acknowledge commands after worker state changes. Reset starts a new acquisition epoch with clean queues and a new origin. Never rewind a running LiDAR clock. Distinguish requested simulation speed from achieved sim seconds per wall second. *Implemented in V1 (2026-12-12), see "Live viewer (V1)" below.*
- **Single Pass constraint.** Keep the stage fixed. Changing a presentation preset affects only its camera. Display each stream’s acquisition offset and age. Buffer delayed synthesis by timestamp and never pass replay off as live. Run comparisons from cached observations. A new physical scenario requires a new run ID.
- **Failure behavior.** Show loading, warm-up, stale, disconnected, incomplete and unsupported states. Clear obsolete results after seeking, reset or changing input. Bound preview queues and drop old previews before starving acquisition. Count recording loss separately. A browser disconnect must not destroy the run.

### Time base: render-state time (user decision 2026-12-14, option B)

Every RTX-derived sample is stamped with its **render-state time**: the simulation time of the scene state it actually shows, like the exposure time of a real sensor. This holds for any motion, scripted or not; nothing is predicted from the plan.

**One clock: physics (user decision 2026-12-21).** The simulator reads every event time (cart pose, pass and mission origin, robot pose time) on the physics clock, `sim/runtime.py` `sim_now()` = `SimulationManager.get_simulation_time()`, which is the clock RTX stamps on in multi-tick mode (`/ExternalSimulationTime`). The timeline is only played, paused and stopped. Reason: `play()` (and every `initialize_physics()`) advances physics by 2 steps the timeline does not take (Isaac 6.2 and 6.3, every physics rate; `wip/explore/FINDINGS_z_phase_origin.md`), so the two clocks differ by a constant number of physics steps. The "2 updates" of render latency measured 2026-12-14..20 were that offset at 60 Hz physics, not latency. On the physics clock the writer path measures **0 updates** (every-update, multi-tick 20 Hz and 30 Hz) and the get_data path 2 (Isaac 6.3, 2026-12-21).

- **Update rate (2026-12-22).** `capture.timeline.updates_hz` (default 60) is how many times per simulated second the stage is updated. `sim/runtime.set_update_rate` passes it to Kit and reads it back before the PhysicsScene is authored. The physics rate is a setting of its own, `robot.physics.rate_hz`, so the gait does not depend on the update rate: PhysX takes `rate_hz / updates_hz` steps per update, which must be a whole number. Rules checked at load:
  - at least 30 Hz, because PhysX advances at most 1/30 s per update (at 20 Hz each update moved physics by 0.0333 s, measured);
  - `sensors.ptz.*.video.rate_hz` must divide it, because the payload video takes one frame every whole number of updates.

  An RGB tick rate need not divide it. Between two updates the renderer interpolates the cart pose to the frame's stamp. Measured on step-motion passes (20 Hz at 30 updates, 20 and 23 Hz at 60): the stamp puts a frame 0.375 of the way through a jump and the image shows 0.37 to 0.38 of it, with one clean cart and no ghost (`wip/explore/robot_view/phase.py`, `crop.py`). `tools/check_render_latency.py` alone does not show this, because a jump interval that is a multiple of the frame interval always meets the same frame phase. Thermal was measured only at 30 Hz on 30 and 60 updates, where every frame falls on an update.
- **One PhysicsScene per session (2026-12-21).** Both sessions author `/World/PhysicsScene` (`robot.physics.rate_hz`, 480 Hz) on the session layer before the first `play()` (`physics_stage.build_physics_scene`, which refuses a stage that already has a scene) and never change it. A robot dispatch adds the room colliders, releases the docked robot and re-parses the same scene (`invalidate_physics` + `initialize_physics`); coming home strips the colliders, holds the robot and re-parses. `setup_simulation` is never called mid-run: building or retuning a scene during play put two scenes on the stage and ran the physics clock at 30 steps/s against 480 (`wip/explore/FINDINGS_refclock_16x.md`). The docked robot is held with `articulationEnabled=False`, joints off **and `kinematicEnabled` on every link**: without the last one the links fall under gravity once a scene is live (25 m in one pass, measured). Each re-parse advances physics by 2 steps (4.2 ms); no camera gate reports an anomaly from it.
- **No latency compensation (user decision 2026-12-21).** On the physics clock the instrument render latency measures 0 (writer path every-update, multi-tick 20 Hz and 30 Hz; Isaac 6.3), so the per-pass warm-up probe, `capture.render_latency`, `--render-latency` and every latency subtraction were deleted (`cb00203`). RGB and thermal `sim_t` is the delivered `reference_time` on the physics clock; LiDAR `t_start`/`t_end` and per-point `t` are the device time. New passes carry no `render_latency_s` / `delivered_sim_t` fields and no `time_base.render_latency`; passes recorded 2026-12-14..20 carry them and their `sim_t` is already render-state time, so readers load both. The presentation camera (annotator `get_data`, display only) still reads 2 updates behind: `presentation.live.frame_lag_updates: 2` ([MEASURED 2026-12-21]) is subtracted from its frame time while playing.
- **History (2026-12-14..20).** A warm-up probe (temporary segmentation camera, a 5 cm cart step, on/off events at coprime update gaps for multi-tick rates) measured "2 updates" on the writer path every pass and subtracted it. That value was the timeline trailing the physics clock by 2 steps at 60 Hz physics, not latency. Details: FUSION_LOG 2026-12-14, 2026-12-19, 2026-12-21.
- **Regression check.** `python sim/capture.py --motion steps` records a pass with the cart moving in discrete `pass.motion.step_m` jumps along the constant-speed path. `tools/check_render_latency.py <pass>...` (`evaluation/render_latency.py`, `evaluation.render_latency_check`) then finds the time offsets consistent with truth for each stream: frame-to-frame image changes against the truth jumps, and the LiDAR cart cloud compactness in the cart frame. A stream passes when that set reaches 0 within `tolerance_s`. A static pass must show no change. Run it after an Isaac Sim upgrade: it is the check that the stamps still match what the frames show (2026-12-21: LiDAR offset [0, 0] ms on a pass from before and one from after the deletion).

**Reference passes since the render-state fix (2026-12-14).** The current reference passes are `runs/pass_0008` (LiDAR-only, the equivalent of `pass_0005`) and `runs/pass_0009` (Basler, three RGB cameras, the equivalent of `pass_0007`). Both were recorded from `fix/rtx-render-latency` feff671 with the same plan and seed (42). Background: `pass_0004`. `pass_0005` and `pass_0007` are kept for comparison, with raw RTX stamps 33 ms late. Baselines: CPU only, `--rate 0`, numpy backend; old passes re-evaluated with the same code.

| Metric (ours_numpy / M1 / colour) | pass_0005 → pass_0008 | pass_0007 → pass_0009 | Same-code A/B (stamps off → on) |
|---|---|---|---|
| LiDAR offset vs truth (`check_render_latency`) | 34 → 0 ms | 34 → 0 ms | 34 → 0 ms |
| End drift (ICP benchmark) | +3.29 → −3.71 mm | +3.02 → −5.17 mm | +2.92 → −3.94 mm |
| Displacement RMSE (motion) | 2.64 → 2.62 mm | 2.58 → 3.19 mm | 2.71 → 2.56 mm |
| Offset-invariant displacement RMSE | 2.61 → 2.62 mm | 2.57 → 3.18 mm | 2.70 → 2.52 mm |
| Interior velocity RMSE | 0.0021 → 0.0019 m/s | 0.0021 → 0.0030 m/s | 0.0030 → 0.0021 m/s |
| Cart voxels / foreground cart share | 18,084 → 17,861 / 99.84 → 99.83 % | 17,772 → 17,823 / 99.79 → 99.81 % | — |
| Colour: RGB RMSE / chroma angle / coverage | — | 47.03 → 56.74 / 4.50° → 4.05° / 85.92 → 85.95 % | 58.24 → 57.22 / 4.46° → 4.11° / 85.76 → 86.05 % |

- **End drift.** Displacement is anchored inside the motion, so a constant time shift at constant speed cancels everywhere except where the cart stops. There the old stamps added v·L = 0.25 m/s × 33 ms ≈ +8.3 mm, and the end drift moved by −7 to −8 mm in all three pairs. The remaining −4 to −5 mm is fusion's own end bias, previously hidden by the lag.
- **Unchanged metrics.** Displacement, velocity and colour changes are within run-to-run variation: two identical recordings, `pass_0009` and the A/B "on" pass, differ by 0.6 mm and 0.0009 m/s. Fusion-internal metrics are unchanged.
- **pass_0007 colour.** Its RGB RMSE is not comparable. Its frames are much brighter (mean ≈ 200 vs ≈ 130–165) than every recording made with this code line, including the 2026-12-14 Basler validation run. The same-code A/B shows the fix does not change colour.

### Live viewer (V1, implemented 2026-12-12)

User decision 2026-12-12: live comes first (new V1); replay follows. Slow motion is acceptable: the simulator runs slower than wall clock with the LiDAR re-cast, and the viewer shows sim time plus the real-time factor **measured at runtime** (sim-time delta / wall-time delta over `viewer.rtf_window_s`); no machine-specific rate is assumed anywhere.

```mermaid
flowchart LR
    SIM[sim/live.py · one Isaac process, one stage] -->|live channel runtime.live.port: meta, scan, frame, status| GW[backend/ · python -m backend --live]
    GW -->|control channel runtime.live.control_port: command, ack| SIM
    GW --> FUS[fusion/online.py in the gateway]
    GW -->|HTTP + SSE runtime.gateway.port| WEB[frontend/ · Fusion view, Sensors]
    WEB -->|POST /api/control| GW
```

- **Simulator** (`sim/live.py` → `sim/liveview/session.py`). Loads the stage once and reuses the `CaptureSession` setup (sensors, 3DGS re-cast, body occluders). Each pass is an *acquisition epoch* on one continuous timeline: the timeline is paused, never stopped or rewound, between passes; the epoch origin is the first LiDAR scan boundary after the start command, and device times are rebased to it (`lidar_clock_origin_ns` in the manifest `time_base`, raw device times kept as `raw_*` in memory). Every pass writes `runs/<pass_id>/` like `sim/capture.py` (complete, or partial with `capture_diagnostics.end_reason = reset | shutdown`).
- **Presentation stream.** The presentation camera (`config/ui/presentation.yaml`, not an instrument) gets its own render product; a frame is taken every `round(updates_hz / presentation.live.rate_hz)` timeline updates (sim-time schedule, 15 frames per sim s at the 720p budget), JPEG-encoded off the simulation thread (`jpeg_quality`, bounded `encode_queue`, oldest dropped and counted) and published on the live channel. Frames are live only (not recorded in V1). While time stands (idle, paused, view change) a still frame is rendered with the timeline paused (`presentation.live.still_updates`); this produces no LiDAR scans (verified 2026-12-12). A dispatch keeps the same frame schedule and re-places a follow camera on every update (2026-12-22); nothing is paused then, since pausing freezes the gait.
- **Payload streams.** The robot's heads publish on two streams each: `ptz_<channel>` carries the photograph of an inspection point, `ptz_<channel>_live` what the head sees on the way (`sensors.ptz.preview.live_rate_hz` per simulated second, 0 = off; `sim/liveview/payload_view.py`). They are separate because the gateway keeps the latest frame of each stream, and on one stream the walk would replace the photograph. The simulation thread only copies the buffers; thermal synthesis, reduction and JPEG run on a worker. The live pictures are display only and written nowhere.
- **Live channel** (`portal_core/live/channel.py`). Message kinds `meta` (allowlisted observation manifest per epoch, re-sent in stream order on every new epoch), `scan`, `frame`, `status`, `end`. One ordered queue per subscriber with a bound per droppable kind (`queue_scans`, `queue_frames`, `queue_status`): previews never evict scans; meta is never dropped.
- **Control** (`portal_core/live/control.py`). JSON lines on a separate loopback port. States `idle → running ⇄ paused → completed`, `reset` from any state to `idle` (new epoch), `shutdown` (operator only; the gateway never forwards it). Commands `start, pause, resume, reset, speed, view, camera`; `speed` caps the simulation at a requested rate from `viewer.speed.choices` (or unthrottled) and never speeds it up; `view` moves only the presentation camera to a preset. `camera {eye, target, focal_mm, settle}` (2026-12-15) sets a free presentation view inside `presentation.free_camera` (focal and eye–target distance ranges, a portal-frame box for eye and target; checked by the gateway and the simulator). It stays fixed in the portal frame until a `view` returns to a preset; frames and status report preset `free` and the free pose in `camera`. While time stands each camera command renders a still with `free_camera.drag_still_updates` updates (`settle: false`, while dragging) or `live.still_updates` (`settle: true`, on release). The viewer keeps one camera command in flight and sends only the latest pose (on the large simulator picture: drag orbits, right / middle / Shift drag pans, wheel zooms, double click returns to the preset). It never moves an instrument. The simulator applies a command between updates and acknowledges it only after the state changed; the gateway replies to the browser only with that acknowledgement (400 invalid, 409 rejected by state, 503 simulator unavailable, 504 no acknowledgement within `viewer.control_ack_timeout_s`).
- **Gateway** (`backend/`, stdlib HTTP server, loopback only). Subscribes to the live channel (reconnecting), runs online fusion on every scan through an unbounded queue (fusion never loses a scan to a browser), and fans out to browsers over server-sent events with one queue per browser that holds the latest sample of each stream. Scans for display are decimated to `viewer.browser.max_points_per_scan` and transformed to the portal frame with the recorded calibration; fusion and recording use full resolution. Device health per stream: measured rate (wall), nominal rate (per sim s), received, missing (sequence gaps: scan periods, frame numbers), age, transport latency, state (`ok`, `stale`, `no data`, source state while not running, `not captured` for configured instruments without capture code). Missing data is never filled from neighbours. Every scan, frame and fusion result carries the acquisition identity it was produced under (`generation` per simulator or replay session + `epoch`); the gateway drops data of any other acquisition under its state lock, so nothing from before a reset or a simulator restart is shown as current. State changes and their broadcast share one lock, and a (re)connecting browser gets its snapshot and event queue atomically (no replayed or missed events).
- **What the gantry records during a re-inspection** (`capture.seal`, `sim/liveview/recording.py`). Nothing by default. The gantry's recording is sealed when the cart leaves its window and stays sealed while the robot is out, whether it is dispatched during the pass or after it. The instruments go on running and streaming to the viewer. `keep_recording` lists the cameras and LiDARs that go on recording, by id: a LiDAR its scans, a camera its video. After a pass they go to `robot/mission_*` under the pass. The lossless frames cover the cart's window only.
- **Replay through the same format** (`python -m backend --replay <pass>`): a recorded pass is replayed as `meta/scan/frame/status` messages with the same state machine (start, pause, resume, reset, speed); `view` and `camera` are rejected because a replay cannot move the camera. The viewer says 回放.
- **View recording (2026-12-22).** A saved pass also keeps what the live channel showed besides the instruments: the simulator's picture, the payload pictures and the mission status, in `runs/<pass>/view/` (`portal_core/runs/view_recording.py`). A replay sends them again, so it also shows the robot's part. One pass measured 63.5 MB of 1,430 MB. They are pictures for display; fusion and evaluation do not read them. A pass without `view/` replays its instruments only, and the pages say 没有录制.
- **Replay seek and prefetch (2026-12-15).** `seek {t}` is a browser command for recorded passes only (`portal_core.live.control.REPLAY_COMMANDS`; not a simulator command, the live link rejects it). Fusion is incremental, so a seek starts a new epoch and re-delivers every recorded item with time ≤ t as fast as possible, then holds paused; `status.seeking` carries the target while it runs. Recorded items are loaded and encoded ahead of delivery on `viewer.replay.prepare_threads` workers, `lookahead_items` ahead; order, content and acquisition identity are unchanged (`tests/unit/backend/sources/test_replay.py`). On pass_0010 (3 × 5 MP RGB, ~120 ms PNG decode + JPEG encode per frame) a full unthrottled replay takes ~21 s (0.36× real time; ~0.1× single-threaded) and a seek to 3 s ~6 s; while fast-forwarding, fusion per-scan time can exceed the 100 ms budget (desktop, not a live condition). Single-step remains planned.
- **Viewer (redesigned 2026-12-22, user's choice of 方案二).** One screen, no page scroll, light and dark. Labels are English since 2026-12-23 (user's choice: replaced, no language switch); the Chinese page names in this section map to Pass (过车), Re-inspection (复检 / 机器狗), Result (结果), Fusion (融合), Sensors (传感器), History (历史巡检), Performance (性能) and New inspection (新建巡检). The rail on the left holds 新建巡检, the three steps of the current inspection (过车, 复检, 结果) and the other pages; keys 1 to 7 open them in that order. 过车, 机器狗, 融合 and 传感器 share the time bar.
  - **过车**: one large picture and a strip of the others (instruments, simulator picture, fused cloud, map from above). Clicking a small one makes it large. The panel 数据 shows the findings and the charts over time, and can be closed.
  - **机器狗**: the simulator picture, the map and the two payload pictures, one card per inspection point with its state, and 派出机器狗.
  - **结果**: the findings of an archived inspection, each with the picture that shows it, the value against its threshold, the possible parts, the decisions and their reasons, and the limits stated in the report.
  - **融合**: the fused cloud (orbit, pan, zoom; colour 彩色 / 温度 / 按 LiDAR / 距离; camera presets of `viewer.display.orbit_presets`), a layer menu, the findings with their evidence, the level at each axle end, the cart, and four charts. Layers never change fusion. The display point budget `viewer.display.scan_point_budget` is sent as `max_points_per_scan`.
  - **传感器**: all configured instruments at once, or one of them large with its numbers, calibration and model. Thermal shows apparent °C under the cursor.
  - **历史巡检**: the archived inspections by day, with 看结果 and, when the pass was saved, 回放.
  - **性能**: see §6, "Viewer 性能 page".
  - **新建巡检**: cart or empty track, faults per axle end, speed, cameras, 性能记录 and 保存录制 (off by default), and the command line they give. 启动仿真 starts the simulator and then the pass. The browser sends options only: `backend/sim_launcher.py` validates them with `portal_core/simulator_cli.py` and runs the fixed command `$ISAAC_SIM_DIR/python.bat sim/live.py <flags>` as a child process, logging to `<output root>/sim_live_logs/`. A click on 启动仿真 is the user's approval for that Isaac run; `viewer.sim_launch.enabled: false` turns it off. 停止仿真 sends the simulator's `shutdown` command (process tree ended after `viewer.sim_launch.stop_timeout_s`). `/api/control` still rejects `shutdown`.
  - **Time bar**: the steps of the inspection, a mark where each alert first appeared and where each photo was taken. In replay it can be clicked and dragged.
  - Missing, stale and not-captured data stay labelled and are never filled; the viewer computes no fusion quantity (`tests/architecture/test_backend_frontend_roles.py`).

## 8. Fusion Lab (design intent, not implemented)

V2 has not been started; nothing in this section exists in the code. It records the intended shape so the A/B
semantics are settled before it is built.

Use a left input panel, a central linked 3D and image view, a right inspection panel and a shared timeline. Discover available devices from the run metadata and expose their individual IDs. Provide select-all, clear, solo, compare and save actions. Keep a visible list of exclusions with reasons.

| Recipe | Required observations | Processing and interpretation |
|---|---|---|
| Dual LiDAR | Both LiDARs | Transform to portal coordinates, preserve point source IDs, correct moving returns, inspect blind areas against either single side |
| RGB projection | One or both LiDARs and a selected RGB instrument | Project only visible points using calibrated optical axes, image bounds and occlusion checks. Keep unmatched points uncolored |
| Thermal mapping | At least one LiDAR and a thermal frame with overlapping coverage | Attach °C, frame ID and residual to visible surfaces. Flag missing pixels. Avoid inferring temperature from palette colors |
| Acoustic localization | A configured array and candidate geometry for 3D association | Overlay a near-field response map or a constrained source estimate. Show ambiguity and spatial resolution. A single array peak alone does not establish a unique 3D point |
| Component fusion | Estimated cart motion and relevant evidence streams | Group by axle, side and time. Explain which modality supports a defect and which locates it. Abstain on ambiguous association |

Single-device inspection remains available even when a recipe cannot run. Disable invalid recipes with the missing prerequisites. The first comparison should be left-only versus dual LiDAR, followed by right-only versus dual LiDAR. For a multimodal example, select both LiDARs, RGB and both thermal cameras. Add the acoustic pair to inspect a suspected bearing. Display RGB and temperature on separate selectable layers with distinct legends.

**A/B semantics.** Lock pass, acquisition window, coordinate frame, camera pose and metric definition. Keep the same scale for comparable values. Record which input, algorithm or parameter differs. Changing computational inputs invalidates derived results. Hiding a layer only changes rendering. Label cached results with the selection that produced them and discard late responses from obsolete requests. Show results for missing data as unavailable. For geometry coverage use a common reference surface or explicit shared ROI and denominator. Never equate higher point count with better coverage.

**Reconstruction and tracking.** Estimate along-track motion from observations. Transform cart returns into a common cart frame at their individual times, then accumulate over a selectable window. Keep static background separate. Expose observed surfaces, gaps and registration residuals. Estimate signed velocity from elapsed simulation time. Compare against trajectory or mesh truth only in evaluation. Report RMSE, coverage and valid sample counts together.

## 9. Data and integration contract

Extend the pass layout additively and keep existing runs readable. The recorded-pass layout as built is in
[PROJECT_SPEC "数据格式"](PROJECT_SPEC.md) and in DEVELOPER_GUIDE §7; the backend API below is implemented. The
following four locations are **design intent**, for the Fusion Lab and the experiment workflow:

| Location / path | Purpose |
|---|---|
| `runs/pass_XXXX/presentation/<preset>/` | Isaac Sim rendered frames or video with timestamp mapping. Independent of the nine instruments |
| `runs/pass_XXXX/viewer/index.json` | Stream IDs, units, frame IDs, sample times, relative payload references, source type, scene revision, acquisition epoch and missing ranges |
| `experiments/<experiment_id>/selection.json` (experiment plans under `experiments/`) | Frozen A/B recipes, versioned experiment plans, source references, calibration and software revisions |
| `<output_root>/<pass_id>/experiments/<experiment_id>/results/` (validated output root) | Derived clouds, measurements, alerts, quality diagnostics, metrics and report (written to the validated output root; isolated from shared recorded runs when `output_root` is overridden) |

Example saved comparison, with illustrative IDs only:

```json
{
  "pass_id": "pass_20261218_143052",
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

**Gateway API (implemented).** `GET /` viewer; `GET /api/config` (instruments with calibration/intrinsics/FOV/`vfov_bounds_deg` from `sensors.yaml` + `scene_calibration.json` in live mode or strictly from the run manifest in replay mode, presets and `presentation.preset_cameras`, `portal` static wireframe geometry including `ground_z` and `rail_top_z`, `display` thresholds/palette/`scan_point_budget`/`coverage`/`rgb_frustum` from `viewer.yaml`, speed choices, source kind); `GET /api/snapshot` (current state including `removed_bg` and `display_options` for reconnecting browsers); `GET /api/events` (SSE: `snapshot, meta, status, health, scan` with ring-unbiased display decimation and `range_b64`/`intensity_b64`, `frame` with `camera` intrinsics/pose, `fusion` with `fusion/`-owned `displacement`/`track_displacement`/`bbox_portal`/`alert` (Alert JSON, 2026-12-15; replaces the former empty `alerts` list)/`thermal_hotspots`/`removed_bg`/`colour`, `fusion_cloud` (with `rgb_b64`/`coloured_b64`/`range_b64`/`colour` from `fusion/rgb/colouring.py`), `ack, connection`; every event carries `source`, `epoch`, `pass_id`); `POST /api/control` `{cmd, args}` (`seek {t}` in replay only); `GET /api/sim` / `POST /api/sim` `{action: start, options}` / `{action: stop}` (simulator process, see §7); `GET /api/inspections` (archived inspections, newest first), `/api/inspections/detail?id=` (`report`, `photos`, `log` of decisions, `recorded` and `view_recorded`, and `best_views`: for each heat finding the pass time of the thermal frame with the most pixels near its temperature), `/api/inspections/photo` (only a photo the report names) and `/api/inspections/gantry` (what one gantry camera saw at a time, from the saved pass) (2026-12-22, `backend/inspection_history.py`); `GET /api/runs` (recorded passes under `runtime.runs_root`: pass ID, creation time, stream count per kind, completed flag; observation manifest keys only) and `POST /api/source` `{kind: live}` / `{kind: replay, pass}` (2026-12-15: stops the current source, starts the new one with a fresh gateway state and configuration, broadcasts `source`; callbacks of the replaced source are ignored); `POST /api/display` `{"removed_bg"?: bool, "max_points_per_scan"?: int}` plus `client_id` with `subscriptions` `{presentation, scans, rgb_streams, thermal_streams}` per browser (display-only gateway options controlling on-demand `removed_bg` serialization, per-browser stream payloads and per-scan display point budget within configured `[min_points_per_scan, max_points_per_scan_cap]` without altering fusion; rejects empty/unknown fields or out-of-range/invalid values with HTTP `400`). Time-indexed samples, comparison jobs and export remain planned.

**Gateway responsibilities.** Expose run discovery, stream metadata, time-indexed samples, acknowledged controls, comparison jobs, job status and export. Use existing interfaces where possible. A local HTTP API with event streaming and binary media is a candidate. Send pass ID, acquisition epoch, request ID, sensor ID and sim time alongside each preview. Use bounded, cancellable jobs for expensive comparisons. Never expose the Isaac Sim Python execution port to the browser. The viewer must be able to replay a saved pass without an Isaac Sim installation.

## 10. Viewer acceptance checks

V0 and V1 were accepted on 2026-12-12; their evidence is in FUSION_STATE. These are the checks for the stages that
remain.

| Stage | Demonstration | Evidence to retain |
|---|---|---|
| V2 Replay + Fusion Lab | Replay a short pass, pause on a wheel, seek backward, step and switch pages. Try a missing frame. Compare a single LiDAR with both, hide a layer, change inputs and reopen the saved experiment | Same cursor and sample identities across pages, explicit gaps, no fabricated frames. Layer toggle preserves numerical output. Input change recomputes. Reload resolves the same sample set and metrics within documented tolerance |
| V3 | Inspect RGB, thermal and acoustic evidence on the same estimated component. Disable one input. Review track and geometry | Linked observations, units, uncertainty, unavailable states, no unsupported evidence in exported alerts |
| V4 | Repeat a seeded clock or dropout experiment; benchmark full sensor load with live control (basic controls, reset and reconnect are V1) | New run isolation, measured capture and preview rates, GPU usage, before/after errors, replay reproducibility and explicit limits on live modes |

Treat numerical thresholds as configurable until accepted. Test an empty pass, a clean cart, a known single defect and conflicting observations. Report precision, recall, F1, localization error, coverage, dropped samples and processing latency where meaningful. Rendering performance and algorithm accuracy are separate outcomes.


## RGB acquisition · implemented 2026-12-14

The hardware decision, mounting geometry, derived fields of view and blur-free exposure limits are in
[PROJECT_SPEC](PROJECT_SPEC.md) ("3 × RGB" and "侧面 RGB 扩展"). This section covers only how the code implements
them. The earlier 1080p/30 Hz, 16:9 and 136° side settings are superseded.

Resolution is set only in `config/sensors/rgb.yaml`, read as `sensors.rgb`: `rgb.profiles.<live|dataset>` and optional `rgb.camera_overrides.<camera>.<profile>` (`resolution`, `fps`). The loader rejects non-positive or odd sizes, sizes whose aspect differs from the sensor and sizes above the sensor resolution or rate, with the full key path; it also checks the nominal sensor size against resolution × pixel size (1 %) and the lens image circle against the sensor diagonal (8.75 mm). Intrinsics are derived from the lens focal length, sensor size and effective resolution (`portal_core.calibration.pinhole.rgb_acquisition_parameters`, `rgb_fov_deg`, `instrument_camera_calibration`), and the render camera uses the sensor width as aperture; `devices.<camera>.effective` in the manifest records the profile, resolution, fps, fx/fy/cx/cy, exposure, distortion, PNG level, JPEG quality and where each value came from. Recorded PNG is lossless (zlib level `rgb.png_compress_level`, any level is lossless); live JPEG quality defaults to configurable 80. `rgb.exposure_s = 0` is the user's ideal-simulation choice (2026-12-13), to be replaced from the real camera.

Lens model: `rgb.distortion` (top) and `rgb.side_mount.distortion` (side lens) hold OpenCV pinhole (Brown–Conrady) coefficients k1, k2, p1, p2, k3 on normalized image coordinates. All zero is the ideal pinhole and reproduces the earlier projection bit for bit (the zero path is not evaluated through the polynomial). `portal_core.calibration.pinhole.project_point` and `frontend/logic/projection.js` apply the same model to the recorded calibration; `pixel_ray` inverts it. Nonzero coefficients also apply `OmniLensDistortionOpenCvPinholeAPI` to the RTX render camera so rendered pixels and projection share one model (renderer side not yet validated with nonzero values). Values are placeholders until a lens is selected and calibrated.

With `render_mode: rtx_multitick` frame times lie on the 1/fps grid, 0.0500 s apart at the configured 20 Hz ([USER 2026-12-19]). With `every_update` a frame time is the first update in each 1/fps slot, so it is quantized to the update step; 23 Hz at 60 updates then alternates between 2 and 3 updates. Every frame keeps its exact render time.

RGB frames are delivered by one Replicator writer per camera (`sim/acquisition/rgb.py` RgbFrameWriter, the mechanism LiDAR uses): pixels and reference time come from the same payload, so an image is never paired with another frame's time. Each delivery is kept or counted under one reason (`capture_diagnostics.<camera>.deliveries`: repeated reference time, same cadence slot, outside window or pass, no reference time, empty buffer, shape mismatch, PNG write failed); `capture.rgb_io.max_consecutive_bad_frames` wrong-shape buffers in a row fail the pass. A PNG write failure removes that frame from the index and writes the pass with `completed: false` and `rgb_errors`; a failed live pass writes `INCOMPLETE.json` and the control command gets an error ack while the simulator keeps serving. RGB encoding runs off the simulation loop (`capture.rgb_io`): PNG encode and write on a thread pool whose bounded queue blocks the loop when full (a frame is never dropped; the index is written in acquisition order and every file is flushed before the manifest), and live display JPEG on a worker whose bounded queue drops the oldest waiting frame (one publisher per pass; published, dropped, errors and pending-at-close in `capture_diagnostics.loop_timing.rgb.live_jpeg`; recorded data are unaffected). RGB stops (PNG drained, live JPEG flushed) after the timeline stops and before the live channel closes. `png_threads: 0` / `live_jpeg_queue: 0` restore on-loop encoding for A/B measurements. `capture_diagnostics.loop_timing` splits wall time per update into `app.update()` (all render products and LiDAR callbacks) and RGB work.

The viewer discovers RGB instruments from the instrument inventory, retains one image/frame identity per camera, and renders each camera as a toggleable 3D frustum + textured image-plane layer in Fusion view using that frame's recorded intrinsics, extrinsics, and lens distortion (and in `#sensors` raw detail). Gateway relays observations and existing fusion output; no new fusion algorithm is introduced. Missing RGB channels remain missing in legacy recordings.

## M3 thermal contract · implemented 2026-12-14

Code:  `portal_core/sensors/thermal.py` (pure; encoders, decoders, validators, `associate_part`), tests `tests/unit/portal_core/sensors/test_thermal.py`. User decisions D1–D9 (2026-12-14) are recorded in PROJECT_SPEC; temperature values are placeholders.

**Units.** Temperatures in °C (float), recorded pixels in kelvin steps (uint16), times in float64 pass-relative seconds, lengths in metres. Never derive a temperature from palette colours.

**Optics (D1).** FLIR A70 95° lens, 640 × 480 at 30 Hz. The spec FOV 95° × 74° is reproduced by OpenCV pinhole distortion (`sensors.thermal.distortion`, k1 = −0.118725 derived from the spec FOV, replace with calibration). `thermal_intrinsics()` sets fx = fy so that the horizontal image edge maps to ±47.5° through the distortion (fx = 341.515 px, cx = 320, cy = 240); the loader requires the implied vertical FOV within 0.5° of 74° and a monotonic radial map to the corner. Projection everywhere (portal_core, viewer, fusion) uses the same model as RGB. Rendering (T2, measured 2026-12-14): Isaac Sim 6.2 RTX renders `OmniLensDistortionOpenCvPinholeAPI` with an effective focal about 5 % shorter than the schema fx, so the schema fx/fy are multiplied by `sensors.thermal.render_fx_scale` (1.0544, measured); recorded intrinsics are unscaled. Static check: segmentation centroids of the bearing caps vs projection 1.35 / 4.25 px rms (right / left); moving pass 1.7 / 2.1 px rms after the time offset below.

**Recorded frames (D3).** `runs/<pass>/thermal_<side>/<sim_t:020.9f>.png`: 16-bit grey PNG, `raw = round((T_C + 273.15) / kelvin_per_lsb)`, `kelvin_per_lsb` = 0.01, 0 = no data, 65535 = saturated (`celsius_to_raw`, `raw_to_celsius`, `encode_png16`, `decode_png16`). `thermal_<side>/frames.json` entries (`FRAME_ENTRY_KEYS`): `generation, epoch, pass_id, stream, instrument (true), kind ("thermal"), seq, sim_t, raw_sim_t, reference_time, width, height, encoding ("png16_kelvin"), kelvin_per_lsb, file`. Frame times are the render times of the 30 Hz frames, same clock as LiDAR and RGB.

**Manifest.** `streams.thermal_<side>` = `{kind: thermal, instrument: true, directory, index: frames.json, encoding: png16_kelvin, unit: K, kelvin_per_lsb, frames, frames_per_sim_s, resolution}`. `calibration.thermal_<side>` = same structure as an RGB instrument calibration (`instrument, frame, frame_id, sensor_to_portal, intrinsics {width, height, fx, fy, cx, cy, focal_mm, horizontal_aperture_mm, hfov_deg, distortion}, pose`). `devices.thermal_<side>` = `{kind: thermal, model, profile, effective {resolution, fps, hfov_deg, vfov_deg, distortion, netd_mk, psf_sigma_px, bolometer_tau_s, kelvin_per_lsb, render_mode}, synthesis {model: "instance segmentation + temperatures.yaml + broadband emissivity", note: "synthetic, not radiometrically calibrated"}}`. `capture_diagnostics.thermal_<side>` = frames expected / kept / missing and delivery counters (as RGB). `plan.defects` (generation-only section) lists the injected faults.

**Truth (generation only, never read by fusion/gateway).** `truth/thermal_<side>/<sim_t:020.9f>.png`: 16-bit instance index per pixel (0 = no prim / 3DGS), `truth/thermal_<side>/instances.json`: index → prim path, `truth/thermal_events.json`: applied defects with per-part true and apparent temperatures and emissivities. Masks allow offline re-synthesis with a new temperatures.yaml (D4).

**Live (D6).** Published with the existing frame message, 15 Hz (every 2nd 30 Hz frame): JPEG payload = iron palette over the fixed `sensors.thermal.preview.range_c`; entry = `LIVE_ENTRY_KEYS` = frame entry + `camera` (calibration), `palette`, `range_c`, `rendered_wall`, `radiometric` `{width 160, height 120, dtype "<f2", unit "C", b64}` (block mean of the °C image; `radiometric_grid`, `decode_grid`) for the cursor readout. Acquisition identity (generation, epoch, pass_id, seq) as RGB. *Review fixes 2026-12-14:* the colour table is `sensors.thermal.palettes.<palette>` (config, single source for the preview JPEG and the viewer, served as `/api/config` `display.thermal.palette_stops`); live and replay meta carry `streams.<thermal>.preview_hz` (the delivered rate) so fusion scales its time-alignment tolerance (`max_frame_offset_s` × fps / preview_hz) and the gateway health counts the preview seq stride.

**Gateway events.** `frame` (unchanged event; `entry.kind == "thermal"`, `jpeg_b64`, entry as above). `fusion_cloud` gains `thermal` = `THERMAL_LAYER_KEYS`: `unit "C", stat "median", temperature_b64` (float32 per cloud point, NaN = not observed), `p90_b64` (float32), `observed_b64` (uint8 0/1), `observations_b64` (uint16), `range_c`, `hotspots`, `streams`; arrays have the cloud's point count and order (`encode_thermal_layer`, `decode_thermal_layer`, `validate_thermal_layer`). `fusion` (per scan) gains `thermal_hotspots` (list). Hotspot = `HOTSPOT_KEYS`: `id, side, centroid_cart_m, bbox_cart_m {min, max}, centroid_rel_m` (X relative to the cart centre), `n_voxels, t_peak_c, t_stat_c, t_reference_c` (median of observed cart voxels), `delta_c, part` (nominal part name or null), `part_distance_m` (null with part), `evidence {streams, frame_seqs, t_first, t_last}, state "candidate"` (alerts are M4). Additive since 2026-12-14 (`HOTSPOT_OPTIONAL_KEYS`, absent in older recordings): `part_candidates` = `[{name, distance_m, centre_distance_m}]`, the other nominal parts whose volume also contains the centroid (or that lie within `max_part_distance_m` when none contains it), best first; the viewer lists them as "alt:".

**Fusion (T4) config & implementation** `fusion.yaml thermal:` `enabled, max_frame_offset_s` 0.017, `frame_buffer_s, sampling, accumulation_samples, min_observations, hotspot {abs_threshold_c, apparent_rise_c, statistic, min_voxels, cluster_gap_voxels, max_part_distance_m}, nominal_parts` (D8: name, `xyz_m` in the cart frame with X relative to the cart centre, `radius_m`; derived from cart_model design values, not truth). Fusion's cart frame has an arbitrary X origin; the cart centre is the midpoint of the stage-6 robust X extent (validated on synthetic traversals with arbitrary X origins in T4). `associate_part()` returns the nearest part whose sphere surface lies within `max_part_distance_m`. Implemented in `fusion/projection.py` (shared exact projection/z-buffer helpers, bit-identical for RGB), `fusion/thermal/mapping.py` (`ThermalMapper`, `ThermalFrameStore`, `VoxelThermal`, `cluster_voxel_keys`, `detect_hotspots`), and `fusion/online.py` (`add_thermal_frame`, `thermal_cart_cloud`, `thermal_layer`, failure-isolated per-scan `thermal` and `thermal_hotspots`).

**Integration (T3, 2026-12-14, `feat/m3-thermal`).**
- **Live frames.** `portal_core.thermal.live_frame` builds the live thermal frame (iron JPEG + radiometric grid, `LIVE_ENTRY_KEYS`). The simulator capture and the gateway replay both use it; replay uses the recorded device `profile.preview` and the same preview rate, so replay looks like live.
- **Fusion input.** In live and gateway replay, fusion gets the 15 Hz 160 × 120 radiometric grid. `tools/run_fusion.py --replay` gets every recorded 30 Hz frame as full-resolution °C (`temp_c`) and writes `thermal_layer.json`, `cart_cloud_thermal_rows.npy` and `summary.thermal`. Since the review fix the tolerance follows the delivered rate: on `pass_0010` at preview cadence 64 of 129 scans had no thermal frame with the 30 Hz tolerance (coverage 32.4 %); with `preview_hz` 0 of 129 (42.3 %, offline 30 Hz: 42.5 %).
- **Gateway relay.** The fusion worker attaches fusion's thermal layer to `fusion_cloud.thermal`, with the same stride as the displayed cloud (`decode_thermal_layer` / `encode_thermal_layer`, relay only). If the rows differ, it sends `{available: false, error}` and keeps the geometry cloud. Per-scan `thermal_hotspots` were already relayed.
- **Unchanged behaviour.** RGB colour output is bit-identical on a `pass_0009` replay after the merge.
- **Validation pass** `runs/pass_0010`: 3 RGB, 2 thermal and LiDAR, `hot_bearing` axle 1 left +40 °C, render-state time.
  - Offline replay: 1 hotspot, `bearing_1_left` (part distance 0), peak 70.7 °C, Δ +43.8 °C over the cart reference 26.8 °C, 83 voxels. Thermal coverage 42 % of 17,776 voxels; 0 periods over budget.
  - Live (`sim/live.py --defect hot_bearing:1:left:40` + gateway + viewer): the same part at 70.6 °C, Δ +43.7 °C, 60 voxels. Coverage 31 % from the 15 Hz grid. (Recorded before the alignment fix; with it live coverage matches offline, see Fusion input.)

**M3 results (T6 evaluation, T7 cost; 2026-12-14, `feat/m3-eval`).** Synthetic thermal from placeholder temperatures; not hardware.
- **T6 batch (D9).** `tools/thermal_batch.py` records the plan from `synth/thermal_fault_batch.py` (`temperatures.batch`): 10 passes per fault type plus `healthy_passes` 2, each pass with its own recorded runtime seed (`batch_plan.json`). Passes are LiDAR + thermal (`--rgb off`), one process each, with a hard timeout, resumable, written outside the runs roots.
- **Evaluation.** `evaluation/thermal_accuracy.py` (`evaluation.thermal_accuracy`; truth read only here) matches each fused voxel to a prim (truth alignment + frozen cart reference, as colour accuracy). Truth is the prim's apparent temperature (`truth/thermal_events.json`). It reports per part group (bearing, wheel, axle, body, fault) the observed fraction and median / p90 / max |error|, plus detection (a hotspot associated with the faulted part), localisation (hotspot centroid to the faulted voxels' centroid) and false alarms.
- **Results (22 passes):**

| Scenario | Detected | Localisation median / max | False alarms | Fault fused − truth |
|---|---|---|---|---|
| hot_bearing | 10/10 | 3.6 / 9.3 mm | 0 | −0.03 °C |
| hot_wheel | 9/10 | 31.8 / 99.3 mm | 33 (in 9 passes) | −0.01 °C |
| healthy | — | — | 0 | — |

  Unfaulted observed parts show median |error| 0.02–0.04 °C; the p90 values (0.6–9 °C) come from edge mixing. Axles are about 1 % observed.
- **Wheel false alarms** have two causes. Leak fragments: 3–10-voxel clusters at the hot wheel's temperature on other parts, accepted because `hotspot.min_voxels` is 3. Part ambiguity: the bearing sphere sits inside the wheel hub, so in pass_0015 the main wheel cluster was assigned to `bearing_1_right`.
- **The one miss** is the threshold working as configured: +16.1 °C × emissivity ≈ 14 °C excess, below `apparent_rise_c` 15 °C.
- **User decision 2026-12-14 (implemented on `fix/m3-hotspot-rules`):** see "Hotspot rules" below.
- **Plots and table:** session artifact `m3_t6_t7_report.md`.
- **T7 cost (RTX 5080, measured per run).** Thermal adds about 10–15 ms per timeline update to the simulation.

| Run | RTF |
|---|---|
| Dataset, LiDAR + 3 RGB → + 2 thermal | 0.114 → 0.103 |
| Dataset, LiDAR only → + 2 thermal | 0.642 → 0.428 |
| Live, LiDAR + 3 RGB → + 2 thermal | 0.198 → 0.178 |

  - Board VRAM above idle: 6.4 → 6.7 GB (dataset), 4.1 → 4.7 GB (live).
  - Synthesis takes 38–44 ms per frame on one worker per camera, off the loop.
  - Fusion (`tools/bench_fusion.py`, stage `9_thermal`, numpy CPU, pass_0010): thermal p50 3.5 / p95 4.3 ms per scan. Per scan period (both LiDARs) p50 34.6 / p95 40.3 / max 49.1 ms against the 100 ms budget, 0 periods over (without thermal 24.2 / 34.4 / 44.2 ms).

**Hotspot rules (user decision 2026-12-14, `fix/m3-hotspot-rules`).** D2 temperatures stay placeholders.
- **Apparent rise.** Fusion only knows apparent temperatures (emissivity and reflected ambient included); it never reads true temperatures or emissivities. A voxel is hot when its statistic exceeds `abs_threshold_c` (apparent) or `t_reference_c + apparent_rise_c`, where `t_reference_c` is the median of observed cart voxels.
  - `apparent_rise_c` = 12.0 °C, derived from the placeholder fault spec: the smallest configured fault must be detectable, min over fault types of emissivity(part) × smallest true `delta_c` = hot_wheel 0.85 × 15 = 12.75 °C (hot_bearing 0.90 × 20 = 18 °C), with 0.75 °C margin for NETD and blur.
  - `tests/unit/fusion/thermal/test_hotspots.py` checks this relation against `config/sensors/temperatures.yaml`. The threshold must be an apparent rise: compared with a true-temperature figure of 15 °C, the +16.1 °C × 0.85 ≈ 13.7 °C wheel would be missed.
- **Minimum size.** `min_voxels` = 12, from the batch2 fragment sizes at `apparent_rise_c` 12. Leak fragments (wrong-surface observations of a hot part) were 1–10 voxels in 22 passes (largest 10); real fault clusters were ≥ 68 voxels. 12 removes every observed fragment with one voxel of margin and stays 5.7× below the smallest real cluster. 8 left 2 fragments and 10 left 1.
- **Part association.** Nominal part volumes are spheres and overlap: the bearing sphere lies inside the wheel hub. When the centroid lies inside one or more volumes, the part with the nearest centre is chosen (ties: smaller sphere), so a centroid in the bearing volume is the bearing. The other containing parts become `part_candidates`. Otherwise the nearest sphere surface within `max_part_distance_m` is chosen. Implemented in `portal_core.thermal.associate_part_candidates`.

**Generation config.** `config/sensors/temperatures.yaml` (all values placeholders, D2): `ambient_c` (also the reflected temperature), `background`, `cart_parts` (fnmatch on the prim path relative to `scene.paths.cart_component`, first match wins, last rule `*`), `static_parts` (scene.paths keys), `faults.{hot_bearing, hot_wheel}` (`parts` patterns with `{axle}`/`{side}`, allowed `delta_c`), `batch` (D9: 10 passes, types, sides, axles). `capture.yaml pass.defects`: `[{type, axle, side, delta_c}]`. Apparent temperature: T_app⁴ = ε T⁴ + (1 − ε) T_ambient⁴ (kelvin, broadband simplification). `sensors.thermal`: `recording {format, kelvin_per_lsb}`, `preview {rate_hz, palette, range_c, jpeg_quality, grid}`, `synthesis {psf_sigma_px, bolometer_tau_s}` (D5: 0), `render_mode` (D7: `rtx_multitick` after the T2 validation, `every_update` fallback). Boundary test: `fusion/` and `backend/` never read `temperatures` or import `synth`.

## Timing robustness · measured 2026-12-21

`evaluation/timing_robustness.py` replays a recorded pass through online fusion after perturbing stamps (clock offset, jitter), loss and delivery time (`experiments/timing_robustness.yaml`). One simulated pass (`pass_20261221_042817`, hot bearing +40 °C, 0.25 m/s), replay evidence; RGB not fed. Delays are relative to a LiDAR scan delivered the moment it ends.

| Perturbation | Result with the current settings |
|---|---|
| Stamp jitter, thermal or LiDAR, 1σ up to 10 ms | alert correct |
| Thermal clock offset | correct to 100 ms (hotspot shifted 17.5 mm); at 200 ms the alert names the wrong part |
| Right LiDAR clock offset | alert correct to 100 ms, but at 100 ms only 21 of 126 scans are fused (cause not investigated) |
| Random thermal loss up to 60 %, or a 2 s gap | alert correct, coverage falls |
| Thermal delivered 20–200 ms late, or reordered by up to 100 ms | alert correct, no scan without thermal, coverage 0.450–0.453 against 0.459 |
| Thermal held until after the stop (AMIP §17) | alert correct, no frame refused, coverage 0.436 |
| One or both thermal cameras lost | alert missed; the inspection states that temperature is unknown (below) |

**Late thermal waits, geometry does not** (`fusion/thermal/mapping.py`). A scan's speed, position and accumulation are computed on arrival. Its thermal mapping is queued per camera until that camera's nearest frame is certain: a frame within half the camera's period, or any frame in tolerance once a later one is in. On-time frames are mapped in the same call, so the unperturbed result is unchanged. The cameras wait separately, so a stuck one does not hold back the other; frames ready together compete per point, and one that comes later fills only the points not yet measured. A frame delivered out of order is inserted by its time. Late scans are occluded against the cart model as it is when they are mapped, which is why their coverage differs slightly. The gateway completes waiting scans when idle (`thermal.pending_poll_s`) and sends the last result again with its new alert.

Before this change (same recording) a scan was mapped once with the frames already buffered: thermal 35 ms late or held past the stop missed the alert, and out-of-order frames were refused.

**Missing thermal is stated.** Every fused result carries `thermal_alignment`: per thermal camera, the scans offered, how many had a usable frame, and the newest frame time. When a camera's share of scans without a frame exceeds `inspection.max_thermal_missing_share` (0.3, a choice), or no thermal camera took part, the inspection view gets a `thermal_missing` gap and the rule seat concludes that temperature is unknown rather than that nothing was found. Scans still waiting when the inspection's wait ran out are a gap whatever their share. The count is time alignment only: a camera that delivers frames but is blocked is not caught.

**Limits.** The recorded content never changes, so an exposure really taken at another moment is not modelled. One pass and one strong fault: a weaker fault will fail earlier.

## Pluggable geometry sensors (design, not implemented, 2026-12-23)

Parked by the user on 2026-12-23 in favour of the agent workflow. Nothing below exists in the code. Evidence: FUSION_LOG
2026-12-23 (续二), probe data `wip/data/depth_probe/20261223_114841` with `runs/pass_20261223_114854`, scripts
`wip/explore/depth_probe.py` and `depth_probe_eval.py`.

**Goal.** Any mix of LiDARs and depth cameras, and of RGB, thermal and sound, by configuration alone. Fusion needs at
least one geometry sensor; a modality that is not installed is reported as not installed, never read as healthy.

**Why it is feasible.** Only fusion's entry is LiDAR-specific: the ring/min-range filter (`select_mask`), the scan
period (`rotation_hz` in `fusion/lidar/motion.py`) and the scan format (`Run.lidar_streams`, `iter_replay`, the live
`scan` message, `sim/acquisition/lidar/`). From portal-frame points and per-point times on, segmentation, motion,
accumulation, RGB, thermal, sound and the decision do not care what measured the points. Probe (simulation, one
pass): a depth camera at the old RealSense mount pitched down 38° gives speed RMSE 4.6 mm/s and displacement RMSE
2.3–2.7 mm (D455 / D435 noise models) against 2.4 mm/s and 2.0 mm for the two LiDARs, and sees all four bearings.
Mounted level it misses the near bearings.

**Design.**

- *Geometry frame* (what `fusion.process` takes): today's scan dict with `kind: lidar | depth`; `points` (LiDAR,
  structured x y z ring t, sensor frame) or `depth` (uint16 H×W, `depth_unit_m`, one exposure time).
- *Geometry source* (`fusion/geometry/sources.py`, pure): per stream `kind`, `period_s`, `sensor_to_portal` and
  `points(frame) -> (xyz_sensor, t)`; registry `{'lidar': LidarSource, 'depth': DepthSource}`. Depth back-projection
  lives in `portal_core/sensors/depth.py` so the gateway can draw the same points.
- *Depth recording*: native frames, `runs/<pass>/<stream>/frames.json` + uint16 PNG (RealSense z16 convention), device
  intrinsics, `min_z_m`, `max_z_m` in the manifest. Conversion stays tunable on replay.
- *Depth instrument*: `config/sensors/depth.yaml` (model, 848×480, FOV, 30 fps, Min-Z / max range from the RealSense
  D400 datasheet table 4-12, stereo noise model, mount pitch); captured through a Replicator writer so frames carry
  render-state time like RGB and thermal.
- *Views that do not overlap*: today every stream registers against one shared cart model, so a view that never
  overlaps it is never added (probe, D405 with 0.5 m range: right side 0 of 233 frames). Seeding rule: a stream that
  has never registered, while another stream registered the track within `seed_max_track_age_s` and the cart moves,
  is accumulated once at the displacement the shared track predicts, then registers normally; after `seed_attempts`
  it stops and says so. LiDARs register from their first scan, so their results must stay bit-identical.
- *Names*: `fusion/lidar` → `fusion/geometry`, `OnlineLidarFusion` → `OnlineFusion`, `rotation_hz` → `period_s`,
  config `lidar_online` → `geometry`, in one mechanical commit.

**Order, each step checked:** (1) seeding, LiDAR replay bit-identical and the probe's right side added; (2) geometry
boundary and names, LiDAR-only, bit-identical; (3) depth contract, probe frames replayed through real fusion match the
probe evaluation; (4) simulated depth instrument, time offset 0 against truth; (5) gateway, viewer, rules ("not
installed" apart from "failed"), validators (≥ 1 geometry device), PROJECT_SPEC nine-instrument invariant and a dated
AMIP revision note; (6) one live inspection with depth + RGB + thermal + sound and no LiDAR, one with today's nine.

**Risks only hardware shows:** stereo holes on dark, shiny bearing caps (no points for thermal to land on); projector
interference between two D4xx facing each other across the track. The empty-track background accelerator stays
LiDAR-only.

## Inspection orchestration · implemented 2026-12-21

AMIP system design step 2 ([AMIP_System_Design_v1.md](AMIP_System_Design_v1.md) §7-§10, §14, §17). Every live
pass is one inspection: the gantry window, a first judgement, at most `inspection.max_missions` robot dispatches,
a judgement after each, and an archived report. The platform mainly serves a re-inspection Agent workflow, so the
decision is a replaceable seat and the orchestrator around it is deterministic.

**Who owns what.**

| Piece | Code | Owns |
|---|---|---|
| Simulation | `sim/liveview/session.py` `lifecycle` | Reports, as a level in every status: `pass_id`, `cart_stopped_t` (first update at or after the plan's `t_move1`, i.e. parked at `x_end`), `window_closed_t` and `coverage` (scans published per LiDAR), `missions_finished` and `last_mission`. Never decides. |
| Orchestration | `orchestration/inspection.py` (pure) | The inspection's state, the view put to the seat, every check on a request, the report. |
| Decision | `decision/policy.py` | Reads the view, answers `dispatch` with a request or `conclude`. `robot.mission.trigger` picks the occupant: `on_alert` = `RulePolicy` (the default; same behaviour as the old per-alert dispatch), `agent` = the row below, `manual` = the operator (the interface's button), `off` = never dispatches. |
| Agent's seat | `decision/agent.py` | `AgentPolicy(ask, timeout_s)`: one model call per view, a small JSON answer, the decision assembled here with every finding and gap listed as unresolved. A failed, slow or unusable answer, or two refused requests, hands the round to the rule and the rationale says so. `backend/claude_cli.py` is the one model client: `claude -p` on the machine's own login, without tools, settings or repository access; the view's text leaves the machine. Selected by `robot.mission.trigger: agent`; `inspection.agent_model` names the model (null = the command's default) and `inspection.agent_timeout_s` bounds one call, checked to be below `decision_timeout_s`. Every live pass then asks at least once, a healthy one too. |
| Host | `backend/inspection_host.py` | Turns status levels and fusion results into events, decides when perception has caught up, calls the seat on its own thread, sends `mission` with the requested waypoints, writes the record. |
| Contracts | `portal_core/inspection/contracts.py` | `inspection_view/1`, `policy_decision/1`, `inspection_report/1`, checked at the seat's boundary. |

**States.** `recording` -> (window closed) `awaiting_perception` -> (every LiDAR's fused `t_end` reaches its last
scan boundary at or before the seal and no scan waits for a thermal frame, or `perception_catchup_timeout_s`) `awaiting_decision` -> `mission` ->
`awaiting_decision` ... -> `archived`; any open state -> `aborted` (reset, a new pass, source switch, shutdown).
The judgement rests on the newest fused result whose evidence ends at or before the seal (`evidence_t`, the end of
the last scan accumulated into the cart), chosen from every fused result when the judgement is made, so nothing the
gantry saw after the window counts, while a thermal frame captured inside it and delivered after it does. A thermal
camera that never delivers costs the whole timeout and is then named in a `thermal_missing` gap. The boundary waited for is `floor(seal / period) * period` per LiDAR.

**Checks on a dispatch request**, in order; a refusal goes back to the seat with the reason (AMIP §14):
the source is live; the robot is enabled; the mission budget is not used up; the cart has been reported parked;
every requested waypoint is configured and named once; every target is a finding of the view. A malformed decision is
refused with the contract error. Rounds are bounded by `max_policy_calls`, and `decision_timeout_s` ends a seat that
never answers, so every inspection ends. The interface's dispatch button is an operator answer and goes through the
same checks. It answers only the operator seat (`manual`) and is refused under `on_alert`, `agent` or `off`. The
dispatch thread rechecks that its inspection is still current before sending, and a lost simulator connection aborts
the open inspection.

**Comparing seats.** `tools/compare_seats.py` plays made-up inspections through the real orchestrator per seat and counts waypoints missed, needless visits, uncovered parts the report does not name, missing images the summary does not admit, refusals and fallbacks. No simulator; network only with `--claude-cli`. A mission's waypoint that was reached but brought no image is `capture_failed` in the view, not `captured`.

**The view** (what a seat may know): findings from the alert and its sidecar (type, component, location,
`value` and `threshold` in `unit` (`C`, or `dB` SPL at 1 m), `defect_confidence` with its definition, `measurement_confidence` and
`association_confidence` = `not computed`, `severity` = `unknown`, evidence streams and interval); gaps
(`perception_incomplete`, `no_perception_output`, `thermal_missing`, `acoustic_missing`, `unattributed_candidate`, `stream_silent`), each with a
sentence, so missing evidence is never read as health; capabilities (robot enabled, payload, waypoints with
`covers`: the parts each camera sees there, `{rgb: [...], thermal: [...]}`, each `<component>@<location>` as in a
finding, or `not configured`); budget; history of missions with their outcomes; earlier refusals. No truth, no
recording paths, no simulator state.

**The record.** `runtime.runs_root / inspection.output_dir / <inspection_id>/` (`inspection_id` =
`insp_` + the pass's timestamp): `decisions.jsonl` (opened, every view, every round's decision and verdict, in
order) and `report.json` (times on the pass's physics clock, initial and final findings and gaps, rounds,
missions, conclusion, limitations; a mission's outcome keeps coming home (`state`) apart from bringing evidence
(`evidence_obtained`, `recording_errors`)). Written atomically, before the pass is marked inspected, whether or
not the pass is saved; a few kB. The run lister ignores
the directory (no `manifest.json`).

**The robot after the window.** The seat is asked after the pass, so the robot leaves after `_finish_pass` and
records into its own writer (`runs/<pass>/robot/`, when saved) rather than inside the pass, as AMIP §7 asks
("Spot 另开窗口"). The mission starts the timeline itself and pauses it again once the robot is held at its dock:
the pause `_finish_pass` requested lands on the next update, so the dispatch must not test `is_playing()`. The
`mission` command takes an optional ordered `waypoints` list (`portal_core.robot.mission.select_waypoints`).

**Limits today.** Re-inspection images are not processed by perception (they are always kept, in the pass's `robot/` when it is saved, otherwise in the inspection's `images/`; the report lists the paths, the view only says whether they were kept), so initial and final
findings are the same and the report says so. The robot saves images only when the pass is saved (no forced
saving, user decision 2026-12-21). Waypoint coverage (`robot.waypoints[].covers`) is computed from
geometry for the parked cart and written by hand; nothing recomputes it when a pose or `x_end` changes. The rule seat
does not read it and still visits every waypoint. Replay sources carry no lifecycle, so no inspection is formed on replay yet.

**Verified 2026-12-21** (simulation, RTX 5080, default configuration, unsaved passes; `wip/explore/inspection_e2e.py`
through `python -m backend --live`): two inspections in one simulator process, each `archived` in 161-166 s wall;
seal at 7.771 / 7.779 s, cart parked at 7.404 / 7.412 s, judgement through 7.7 s with perception caught up; one
finding `bearing_overheat @ axle_1_left` 70.56 C; one dispatch each to `wp_1`, `wp_2`, both `captured` (RGB and
thermal); the dispatch button afterwards refused with HTTP 409 "nothing is waiting for a decision". The robot path
after a pass: `sim_probe --mode mission-short --after-pass` (fast_smoke) 15/15, same trajectory as an in-pass
dispatch. Unit: `tests/unit/orchestration/`, `tests/unit/decision/`, `tests/unit/backend/test_inspection_host.py`
(AMIP §17's three paths, the second dispatch refused, replay never dispatches, malformed and late answers,
timeouts, abort).
