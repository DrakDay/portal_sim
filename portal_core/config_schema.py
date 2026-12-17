"""Typed source configuration for the rail cart portal.

All fields are required unless a default is declared here. Optional feature
sections use null to disable the feature. Metadata is recorded in the resolved
configuration for reproducibility, including device specs not yet used by M1.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal


@dataclass(frozen=True)
class Bounds:
    minimum: float = float('-inf')
    maximum: float = float('inf')
    strict_minimum: bool = False


Positive = Annotated[float, Bounds(0, strict_minimum=True)]
Nonnegative = Annotated[float, Bounds(0)]
PositiveInt = Annotated[int, Bounds(1)]
Unsigned = Annotated[int, Bounds(0)]
Segments = Annotated[int, Bounds(3)]
Fraction = Annotated[float, Bounds(0, 1)]
Percent = Annotated[float, Bounds(0, 100)]
Angle = Annotated[float, Bounds(0, 180, strict_minimum=True)]
Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]
Interval = Annotated[Vec2, 'increasing']
Clip = Annotated[tuple[Positive, Positive], 'increasing']
Resolution = tuple[PositiveInt, PositiveInt]
Size3 = tuple[Positive, Positive, Positive]
Color = tuple[Fraction, Fraction, Fraction]
Side = Literal['left', 'right']
Loopback = Literal['127.0.0.1', 'localhost', '::1']
ISAAC_PYTHON_SERVER_PORT = 8226
DEFAULT_RUNS_ROOT = 'runs'


@dataclass(frozen=True)
class Sides:
    left: float
    right: float


@dataclass(frozen=True)
class RailMaterial:
    diffuseColor: Color
    metallic: Fraction
    roughness: Fraction


@dataclass(frozen=True)
class RailProfile:
    head_thickness: Positive
    web_width: Positive
    foot_width: Positive
    foot_thickness: Positive
    material: RailMaterial


@dataclass(frozen=True)
class Rail:
    gauge: Positive
    head_width: Positive
    height: Positive
    x_range: Interval
    profile: RailProfile
    superelevation: Nonnegative


@dataclass(frozen=True)
class Motion:
    speed: Positive
    start_x: float


@dataclass(frozen=True)
class Cart:
    model: Literal['config/cart_model.yaml']
    asset: str
    width_y: Positive
    length_x: Positive
    length_x_with_wheels: Positive
    height: Positive
    motion: Motion


@dataclass(frozen=True)
class Arch:
    radius: Positive
    center_offset_y: Nonnegative
    center_z: float
    thickness_x: Positive
    segments: Segments


@dataclass(frozen=True)
class PortalFrame:
    post_inner_y: Sides
    post_size_x: Positive
    post_size_y: Positive
    beam_underside_z: Positive
    beam_size_z: Positive
    beam_size_x: Positive
    arch: Arch


@dataclass(frozen=True)
class Envelope:
    lateral_tolerance: Nonnegative
    vertical_tolerance: Nonnegative


@dataclass(frozen=True)
class RequestedMeasurements:
    frame_length: Positive
    overall_length: Positive
    wheel_diameter_approx: Positive
    axle_spacing_approx: Positive


@dataclass(frozen=True)
class PortalConfig:
    ground_z: float
    rail: Rail
    cart: Cart
    portal: PortalFrame
    envelope: Envelope
    requested_measurements: RequestedMeasurements


@dataclass(frozen=True)
class Frames:
    parent: Literal['world']
    prefix: str


@dataclass(frozen=True)
class CameraDefaults:
    horizontal_aperture_mm: Positive
    clipping_range_m: Clip


@dataclass(frozen=True)
class SideMount:
    standoff: Nonnegative


@dataclass(frozen=True)
class Coverage:
    across_y: Positive
    along_x: Positive


SensorType = Literal['rgb', 'thermal', 'lidar', 'acoustic']
Mount = Literal['beam_underside', 'post_inner_face']
# Sensor types each mount can place (sim/scene/placement.py): the beam mount reads the rgb block's body_length/mount_y,
# the post mount reads mount_z/bracket_offset_xyz of the side-sensor blocks.
SUPPORTED_MOUNTS: dict[str, frozenset[str]] = {
    'beam_underside': frozenset({'rgb'}),
    'post_inner_face': frozenset({'rgb', 'thermal', 'lidar', 'acoustic'}),
}


@dataclass(frozen=True)
class SensorInstance:
    """One configured instrument. Parameters come from the SensorsConfig block named by type."""

    id: Annotated[str, 'identifier']
    type: SensorType
    mount: Mount
    frame: str
    side: Side | None = None  # beam-mounted instruments have no side


@dataclass(frozen=True)
class RgbProfile:
    resolution: Resolution
    fps: Positive


@dataclass(frozen=True)
class RgbProfiles:
    live: RgbProfile
    dataset: RgbProfile


@dataclass(frozen=True)
class RgbProfileOverride:
    """Per-camera, per-profile override; omitted fields keep the profile value."""

    resolution: Resolution | None = None
    fps: Positive | None = None


@dataclass(frozen=True)
class RgbCameraOverride:
    live: RgbProfileOverride | None = None
    dataset: RgbProfileOverride | None = None


@dataclass(frozen=True)
class LensDistortion:
    """OpenCV pinhole (Brown-Conrady) coefficients on normalized image coordinates; all zero = ideal pinhole."""

    model: Literal['opencv_pinhole']
    k1: float
    k2: float
    p1: float
    p2: float
    k3: float


@dataclass(frozen=True)
class RgbSensor:
    """Camera sensor (all three RGB instruments). Sensor size = resolution x pixel size; FOV follows from the lens."""

    chip: str
    shutter: Literal['global', 'rolling']
    resolution: Resolution
    pixel_size_um: Positive
    size_mm: tuple[Positive, Positive]        # nominal datasheet size; must match resolution x pixel size
    max_fps: Positive                         # at full resolution
    interface: str


@dataclass(frozen=True)
class RgbLens:
    model: str
    focal_length_mm: Positive
    min_image_circle_mm: Positive             # must cover the sensor diagonal (no vignetting)


@dataclass(frozen=True)
class RgbSideMount:
    mount_z: Sides
    mount_x: Sides
    rpy_deg: Vec3
    lens: RgbLens
    distortion: LensDistortion


@dataclass(frozen=True)
class Rgb:
    model: str
    purpose: str
    frame_origin: Literal['front_face']
    mount_y: float
    body_length: Nonnegative
    rpy_deg: Vec3
    size_xyz: Size3
    sensor: RgbSensor
    lens: RgbLens
    pixel_format: str
    distortion: LensDistortion
    coverage_requirement: Coverage
    body_length_sweep: tuple[Nonnegative, ...]
    exposure_s: Nonnegative
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    png_compress_level: Annotated[int, Bounds(0, 9)]
    profiles: RgbProfiles
    camera_overrides: dict[str, RgbCameraOverride]
    side_mount: RgbSideMount


@dataclass(frozen=True)
class SideSensor:
    model: str
    purpose: str
    mount_z: float | Sides
    rpy_deg: Vec3
    size_xyz: Size3


@dataclass(frozen=True)
class ThermalRecording:
    """Recorded radiometric frames (decision D3): 16-bit PNG, raw = round(T_kelvin / kelvin_per_lsb)."""

    format: Literal['png16_kelvin']
    kelvin_per_lsb: Positive


PaletteStop = tuple[Annotated[float, Bounds(0, 1)], Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)],
                    Annotated[int, Bounds(0, 255)]]


@dataclass(frozen=True)
class ThermalPreview:
    """Live display stream (decision D6): colour-mapped JPEG + radiometric grid for cursor readout."""

    rate_hz: Positive
    palette: Annotated[str, 'identifier']   # key of sensors.thermal.palettes
    range_c: Interval
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    grid: Resolution                       # radiometric grid (width, height) sent with each preview frame


@dataclass(frozen=True)
class ThermalSynthesis:
    psf_sigma_px: Nonnegative              # Gaussian optics blur in pixels (0 = none)
    bolometer_tau_s: Nonnegative           # first-order detector lag; 0 = not modelled (decision D5)


@dataclass(frozen=True)
class Thermal(SideSensor):
    frame_origin: Literal['front_face']
    spectral_band_um: Clip
    resolution: Resolution
    fov_deg: tuple[Angle, Angle]
    fps: Positive
    netd_mk: Positive
    ifov_mrad: Positive
    bit_depth: PositiveInt
    min_focus_m: Positive
    distortion: LensDistortion
    recording: ThermalRecording
    preview: ThermalPreview
    synthesis: ThermalSynthesis
    render_mode: Literal['rtx_multitick', 'every_update']   # decision D7: multi-tick at fps, fallback every update
    render_fx_scale: Positive                               # RTX lens-schema focal factor so renders match the calibration
    palettes: dict[str, tuple[PaletteStop, ...]]            # display colour scales (preview JPEG, viewer)
    bracket_offset_xyz: Vec3 = (0, 0, 0)  # direct mount


@dataclass(frozen=True)
class RangeNoise:
    sigma_near_m: Nonnegative
    sigma_far_m: Nonnegative
    knee_m: Nonnegative
    far_m: Positive


Revision = Literal['REV7', 'REV8']


@dataclass(frozen=True)
class Lidar(SideSensor):
    frame_origin: Literal['center']
    usd_asset: str
    sim_config: str
    sim_variant: str
    hardware_revision: Revision
    channels: PositiveInt
    beam_spacing: Literal['uniform']
    vertical_fov_deg: Angle
    horizontal_resolution: PositiveInt
    rotation_hz: PositiveInt
    min_range_m: Nonnegative
    range_precision_m: dict[Revision, Clip]
    range_accuracy_m: dict[Revision, Positive]
    range_noise: RangeNoise | None
    sim_min_range_m: Positive
    aux_output_level: Literal['FULL']
    bracket_offset_xyz: Vec3 = (0, 0, 0)  # direct mount


@dataclass(frozen=True)
class ArrayGeometry:
    type: Literal['grid']
    rows: PositiveInt
    cols: PositiveInt
    pitch_m: Positive


@dataclass(frozen=True)
class Acoustic(SideSensor):
    frame_origin: Literal['front_face']
    bracket_offset_xyz: Vec3
    channels: PositiveInt
    sample_rate_hz: PositiveInt
    bit_depth: PositiveInt
    array_geometry: ArrayGeometry


@dataclass(frozen=True)
class SensorsConfig:
    frames: Frames
    camera_defaults: CameraDefaults
    side_mount: SideMount
    instances: Annotated[tuple[SensorInstance, ...], 'nonempty']
    rgb: Rgb
    thermal: Thermal
    lidar: Lidar
    acoustic: Acoustic


@dataclass(frozen=True)
class Defect:
    """Injected fault of one pass (generation side; manifest plan.defects; config/temperatures.yaml faults)."""

    type: Literal['hot_bearing', 'hot_wheel']
    axle: Annotated[int, Bounds(1)]
    side: Side
    delta_c: Positive


@dataclass(frozen=True)
class PassMotion:
    """constant: constant speed from x_start to x_end (either direction; speed_mps is the magnitude).
    steps (render-latency regression pass): the cart holds, then jumps
    step_m every step_m / speed_mps (same mean speed and acquisition window)."""

    profile: Literal['constant', 'steps']
    step_m: Positive


@dataclass(frozen=True)
class PassPlan:
    cart_present: bool
    speed_mps: Positive
    x_start: float
    x_end: float
    warmup_s: Nonnegative
    tail_s: Nonnegative
    motion: PassMotion
    defects: tuple[Defect, ...] = ()


@dataclass(frozen=True)
class Timeline:
    updates_hz: Positive


@dataclass(frozen=True)
class LidarCapture:
    sides: tuple[Side, ...]
    prim_name: Annotated[str, 'identifier']
    lidar_bodies: Literal['only_self', 'all_lidar_bodies']
    other_sensor_bodies: tuple[Literal['rgb', 'thermal', 'acoustic'], ...]
    gs_returns: Literal['keep', 'replace']
    replace_static_roots: tuple[str, ...]
    replaced_intensity: Fraction
    validation_scans: Unsigned
    validation_rays: PositiveInt
    # Return processing steps after decoding, in order (sim/lidar_returns.py STEPS); each at most once.
    return_processing: tuple[Literal['gs_returns', 'lidar_bodies', 'range_noise'], ...]
    processing_queue: Unsigned       # 0 = process each scan inside its writer callback; N = one worker thread, N queued


@dataclass(frozen=True)
class RgbIo:
    """Off-loop RGB encoding. Recorded PNG: bounded queue that blocks the loop when full, never drops.
    Live JPEG: bounded queue that drops the oldest waiting frame (counted); recorded data are unaffected."""

    png_threads: Unsigned        # 0 = encode and write on the simulation loop (pre-2026-12-14 behaviour, A/B baseline)
    max_pending_png: PositiveInt
    live_jpeg_queue: Unsigned    # 0 = encode on the simulation loop, never dropped
    live_jpeg_close_timeout_s: Positive   # end of pass: time allowed to publish queued live frames; the rest are counted
    max_consecutive_bad_frames: PositiveInt  # consecutive wrong-shape RGB buffers before the pass fails loudly


@dataclass(frozen=True)
class ThermalIo:
    """M3 thermal synthesis off the loop: one worker per camera (frame order); bounded, the loop waits, never drops."""

    max_pending_frames: PositiveInt
    max_consecutive_bad_frames: PositiveInt


@dataclass(frozen=True)
class RenderLatency:
    """Run-time measurement of the RTX render pipeline latency during warm-up (SENSOR_FUSION time base): a temporary probe
    camera watches a known cart step; RTX samples are stamped with the time of the scene state they rendered."""

    enabled: bool
    step_m: Positive                  # temporary cart offset during warm-up
    step_update: PositiveInt          # warm-up update at which the offset is applied
    hold_updates: PositiveInt         # updates the offset is held before it is removed (two measured events)
    max_latency_updates: PositiveInt  # no change seen within this many updates -> the run fails (never guessed)
    probe_resolution: Resolution
    min_changed_fraction: Annotated[float, Bounds(0, 1)]   # mask change counted above this share of cart pixels
    probe_cameras: tuple[str, ...]    # preference order: the first configured camera instrument's optics are copied


@dataclass(frozen=True)
class CaptureConfig:
    pass_: PassPlan
    timeline: Timeline
    lidar: LidarCapture
    rgb_io: RgbIo
    thermal_io: ThermalIo
    render_latency: RenderLatency
    rgb_enabled: bool = True
    thermal_enabled: bool = True


@dataclass(frozen=True)
class Online:
    background_voxel_m: Positive
    background_dilate_voxels: Unsigned
    corridor_x_m: Interval
    corridor_z_floor_m: float
    motion_bin_m: Positive
    motion_bin_z_m: Positive
    max_speed_mps: Positive
    velocity_window_scans: PositiveInt
    min_foreground_points: PositiveInt
    accumulate_voxel_m: Positive
    register_search_m: Nonnegative
    register_step_m: Positive
    register_min_hits: PositiveInt
    min_observations: PositiveInt
    min_accumulate_speed_mps: Nonnegative
    max_accumulate_register_delta_m: Positive
    extent_percentiles: Annotated[tuple[Percent, Percent], 'increasing']
    latency_budget_s: Positive


@dataclass(frozen=True)
class RgbColour:
    """Data-level RGB-to-LiDAR colouring of the fused cart cloud (fusion/rgb_colour.py)."""

    enabled: bool
    max_frame_offset_s: Positive
    frame_buffer_s: Positive
    selection: Literal['nearest', 'centre', 'weighted']
    min_depth_m: Positive
    image_margin_px: Nonnegative
    occlusion: bool
    zbuffer_width_cells: Annotated[int, Bounds(8, 4096)]
    zbuffer_dilate_voxels: Annotated[float, Bounds(0.0, 8.0)]
    zbuffer_max_dilate_cells: Annotated[int, Bounds(0, 64)]
    occlusion_tolerance_m: Nonnegative
    sample_width_px: Annotated[int, Bounds(16, 8192)]
    offline_source: Literal['png', 'jpeg']
    lossless_sample_width_px: Annotated[int, Bounds(16, 8192)]
    sampling: Literal['nearest', 'bilinear']
    accumulation: Literal['mean', 'median', 'trimmed_mean']
    accumulation_samples: Annotated[int, Bounds(1, 256)]
    trim_fraction: Annotated[float, Bounds(0.0, 0.45)]
    decode_threads: Annotated[int, Bounds(0, 16)]
    decode_policy: Literal['on_demand', 'on_arrival']
    jpeg_decoder: Literal['pil', 'opencv']
    max_pending_scans: PositiveInt
    pending_poll_s: Positive
    stable_count: Unsigned


@dataclass(frozen=True)
class Compute:
    """Compute backend of fusion kernels (fusion/compute.py)."""

    backend: Literal['numpy', 'gpu']
    gpu_min_points: Unsigned
    gpu_max_failures: PositiveInt


@dataclass(frozen=True)
class NominalPart:
    """Nominal part position in the cart frame (decision D8; design values from config/cart_model.yaml, not truth)."""

    name: Annotated[str, 'identifier']
    xyz_m: Vec3
    radius_m: Positive


@dataclass(frozen=True)
class ThermalHotspot:
    abs_threshold_c: float          # voxel temperature above this is hot
    apparent_rise_c: Positive       # ... or this much above the median of all observed cart voxels (apparent deg C)
    statistic: Literal['median', 'p90']
    min_voxels: PositiveInt
    cluster_gap_voxels: PositiveInt  # voxels within this many voxel steps join one cluster
    max_part_distance_m: Positive   # cluster centroid farther than this from every nominal part -> part null


@dataclass(frozen=True)
class ThermalFusion:
    enabled: bool
    max_frame_offset_s: Positive
    frame_buffer_s: Positive
    sampling: Literal['nearest', 'bilinear']
    accumulation_samples: PositiveInt
    min_observations: PositiveInt
    hotspot: ThermalHotspot
    nominal_parts: tuple[NominalPart, ...]


@dataclass(frozen=True)
class DecisionRule:
    """One per-defect rule of fusion/decision.py: a hotspot on <component>_<axle>_<side> becomes defect `type`."""

    component: Annotated[str, 'identifier']
    type: Annotated[str, 'identifier']
    requires: Literal['thermal', 'lidar', 'rgb', 'acoustic']   # modality that must be among the evidence streams


@dataclass(frozen=True)
class DecisionScore:
    full_excess_c: Positive         # apparent excess over the hotspot threshold at which the score reaches 1


@dataclass(frozen=True)
class DecisionConfig:
    """Decision-level fusion (M4 thin slice): hotspots -> Alert JSON (fusion/decision.py)."""

    enabled: bool
    cart_id_format: str             # str.format with {pass_id} and {index} (tracked cart index within the pass)
    min_score: Annotated[float, Bounds(0.0, 1.0)]
    score: DecisionScore
    rules: Annotated[tuple[DecisionRule, ...], 'nonempty']


@dataclass(frozen=True)
class FusionConfig:
    compute: Compute
    lidar_online: Online
    rgb_colour: RgbColour
    thermal: ThermalFusion
    decision: DecisionConfig


@dataclass(frozen=True)
class StaticJitterConfig:
    pair_start_indices: Annotated[tuple[Unsigned, Unsigned], 'increasing']
    threshold_m: Positive


@dataclass(frozen=True)
class NearFieldConfig:
    range_edges_m: Annotated[tuple[Positive, ...], 'nonempty', 'increasing_edges']
    comparison_revision: Annotated[str, 'nonempty']
    comparison_min_range_m: Nonnegative


@dataclass(frozen=True)
class ColourAccuracyConfig:
    surface_max_distance_m: Positive
    gross_rgb_rmse: Annotated[float, Bounds(0, 255)]
    gross_chroma_angle_deg: Annotated[float, Bounds(0, 90)]
    dark_linear_norm: Positive
    query_batch_size: PositiveInt


@dataclass(frozen=True)
class ThermalAccuracyConfig:
    """evaluation/thermal_accuracy.py (M3 T6): fused thermal layer vs generation truth."""

    surface_max_distance_m: Positive     # voxel matched to a reference prim within this distance
    query_batch_size: PositiveInt
    error_percentile: Annotated[float, Bounds(0, 100)]   # reported upper percentile of |error| per part
    localisation_max_m: Positive         # detected hotspot farther than this from the faulted prims counts as mislocated


@dataclass(frozen=True)
class AlertAccuracyConfig:
    """evaluation/alert_accuracy.py (M4): Alert JSON defects vs injected faults, matched on (type, location)."""

    alert_types: dict[str, str]          # injected fault type (capture.pass.defects) -> Alert JSON defect type


@dataclass(frozen=True)
class RenderLatencyCheck:
    """tools/check_render_latency.py: every stream's cart position must match truth at its stamped time."""

    tolerance_s: Positive
    lag_search_s: Interval
    lidar_voxel_m: Positive
    image_change_factor: Positive
    mask_change_fraction: Annotated[float, Bounds(0, 1)]   # thermal truth mask: changed above this share of cart pixels


@dataclass(frozen=True)
class EvaluationConfig:
    static_jitter: StaticJitterConfig
    cart_height_bins_m: Annotated[tuple[Interval, ...], 'nonempty', 'disjoint_intervals']
    near_field: NearFieldConfig
    motion_margin_s: Nonnegative
    colour_accuracy: ColourAccuracyConfig
    thermal_accuracy: ThermalAccuracyConfig
    alert_accuracy: AlertAccuracyConfig
    render_latency_check: RenderLatencyCheck


Rgb8 = tuple[Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)]]


@dataclass(frozen=True)
class HitClass:
    label: Annotated[str, 'nonempty']          # evaluation label (evaluation/m1_lidar.py report)
    viewer: Annotated[str, 'nonempty']         # viewer_palette entry (tools/pointcloud_view.py)


@dataclass(frozen=True)
class PrefixedHitClass(HitClass):
    scene_path: Annotated[str, 'identifier']   # key of scene.paths; its prim path is the class prefix
    # Instead: one prefix <scene path>/<id>/ per recorded instance of this sensor type (ids from the run's calibration).
    sensor_type: Literal['lidar'] | None = None
    # With sensor_type: only this child prim of each instance (e.g. the scene's housing 'body'); None = whole subtree.
    sensor_child: Annotated[str, 'identifier'] | None = None


@dataclass(frozen=True)
class ViewerHitClass:
    name: Annotated[str, 'nonempty']
    rgb: Rgb8


@dataclass(frozen=True)
class HitClassesConfig:
    """Truth hit classes (portal_core/truth.py): evaluation and offline diagnostics only, never fusion."""

    unmapped: HitClass
    prefixed: Annotated[tuple[PrefixedHitClass, ...], 'nonempty']
    other: HitClass
    viewer_palette: Annotated[tuple[ViewerHitClass, ...], 'nonempty']
    # scene.paths key -> prim path for recordings whose manifest has no resolved_config.scene.paths (pre-P2).
    legacy_scene_paths: dict[str, str]


@dataclass(frozen=True)
class Semantic:
    wheel: str
    axle: str
    bearing: str
    frame: str
    bolster: str
    electronics_box: str


@dataclass(frozen=True)
class Wheel:
    tread_radius: Positive
    width: Positive
    flange_radius: Positive
    flange_thickness: Positive
    segments: Segments


@dataclass(frozen=True)
class Axle:
    x: Interval
    radius: Positive
    segments: Segments
    half_length: Positive


@dataclass(frozen=True)
class Bearing:
    radius: Positive
    y_range: Interval
    segments: Segments


@dataclass(frozen=True)
class SideFrame:
    center_y: Positive
    thickness: Positive
    x_range: Interval
    window_x: Interval
    top_profile: Annotated[tuple[Vec2, ...], 'profile']
    bottom_profile: Annotated[tuple[Vec2, ...], 'profile']
    window_z: Interval


@dataclass(frozen=True)
class Plate:
    x: Interval
    z: Interval


@dataclass(frozen=True)
class Bolster:
    top_plate: Plate
    web_x: Interval
    web_thickness: Positive
    web_z: Interval
    half_span_y: Positive


@dataclass(frozen=True)
class ElectronicsBox:
    x: Interval
    y: Interval
    z: Interval


@dataclass(frozen=True)
class BearingHardware:
    radius: Positive
    center_y: Positive
    length: Positive
    segments: Segments


@dataclass(frozen=True)
class AxleCollar:
    radius: Positive
    length: Positive
    gap: Nonnegative
    segments: Segments


@dataclass(frozen=True)
class FrameFasteners(BearingHardware):
    x: Interval
    z: Interval


@dataclass(frozen=True)
class Wing:
    span: Positive
    thickness: Positive
    height: Positive


@dataclass(frozen=True)
class TopFasteners:
    x: Interval
    y: Interval
    radius: Positive
    height: Positive
    segments: Segments
    wing: Wing | None = None  # plain fastener


@dataclass(frozen=True)
class TopKnob:
    x: float
    y: float
    radius: Positive
    height: Positive
    segments: Segments


@dataclass(frozen=True)
class TopButton(TopKnob):
    base_radius: Positive
    base_height: Positive


MaterialName = Literal['paint', 'cover', 'wheel', 'tread', 'steel', 'nut', 'green', 'fastener', 'button']


@dataclass(frozen=True)
class Bake:
    texel_size: Positive
    max_texture_size: PositiveInt
    padding_px: Unsigned
    query_neighbors: PositiveInt
    query_radius: Positive
    extra_sigma: Nonnegative
    back_tolerance: Nonnegative
    coverage_full: Positive
    reference_min_confidence: Fraction
    luminance_ratio_categories: tuple[MaterialName, ...]
    luminance_weights: Color
    ratio_range: Clip
    strength: Fraction
    detail_margin: Nonnegative


@dataclass(frozen=True)
class Material:
    color: Color
    metallic: Fraction
    roughness: Fraction


@dataclass(frozen=True)
class Appearance:
    bake: Bake
    materials: dict[MaterialName, Material]
    textured_categories: tuple[MaterialName, ...] = ()  # uniform PBR materials


@dataclass(frozen=True)
class Reconstruction:
    enabled: bool
    truss_opening_positive_x: tuple[Vec2, Vec2, Vec2]
    wheel_profile: Annotated[tuple[Vec2, ...], 'nonempty']
    tread_profile_segment: Unsigned
    wheel_crease_deg: Angle
    bearing_fastener: BearingHardware
    bearing_washer: BearingHardware
    axle_collar: AxleCollar
    frame_fasteners: FrameFasteners
    top_fasteners: TopFasteners
    appearance: Appearance
    top_button: TopButton | None = None  # omit the button assembly
    top_knob: TopKnob | None = None  # omit the knob


@dataclass(frozen=True)
class CartModelConfig:
    semantic: Semantic
    wheel: Wheel
    axle: Axle
    bearing: Bearing
    side_frame: SideFrame
    bolster: Bolster
    electronics_box: ElectronicsBox
    reconstruction: Reconstruction


@dataclass(frozen=True)
class ScanSource:
    dir: str
    scene: str
    gaussians: str
    cameras: str
    collision_proxy: str
    scale_check: str


@dataclass(frozen=True)
class MeasuredRail:
    center_y: float
    top_z: float
    width: Positive
    x: Interval


@dataclass(frozen=True)
class PillarSides:
    plus_y: float
    minus_y: float


@dataclass(frozen=True)
class ArchCorner:
    radius: Positive
    center_minus_y_side: Vec2
    meets_pillar_z: float


@dataclass(frozen=True)
class PillarAttachments:
    inner_y: PillarSides
    z: Interval


@dataclass(frozen=True)
class CenterDevice:
    y: float
    bottom_z: float


@dataclass(frozen=True)
class MeasuredPortal:
    x: float
    pillar_inner_y: PillarSides
    inner_width: Positive
    beam_underside_z: float
    beam_top_z: float
    arch_corner: ArchCorner
    pillar_attachments: PillarAttachments
    center_device: CenterDevice


@dataclass(frozen=True)
class MeasuredCart:
    top_z: float
    x: Interval
    y: Interval


@dataclass(frozen=True)
class MeasuredRoom:
    floor_z: float
    rail_plus_y: MeasuredRail
    rail_minus_y: MeasuredRail
    rail_top_z: float
    gauge_center_to_center: Positive
    track_center_y: float
    usable_rail_x: Interval
    portal: MeasuredPortal
    cart: MeasuredCart


@dataclass(frozen=True)
class Registration:
    origin_in_room: Vec3
    yaw_deg: float
    cart_x_in_portal_frame: float


@dataclass(frozen=True)
class DerivedAsset:
    output: str


@dataclass(frozen=True)
class Box:
    name: str
    min: Vec3
    max: Vec3
    only_color: str | None = None  # select every colour
    keep_y_bands: tuple[Interval, ...] = ()  # preserve no y bands within the box


@dataclass(frozen=True)
class RedFilter:
    r_min: Fraction
    g_max: Fraction
    b_max: Fraction


@dataclass(frozen=True)
class GaussianEdit(DerivedAsset):
    colors: dict[Literal['red'], RedFilter]
    boxes: tuple[Box, ...]


@dataclass(frozen=True)
class HollowCart(GaussianEdit):
    margin: Nonnegative


@dataclass(frozen=True)
class BackgroundEdit(GaussianEdit):
    restored_for_display: tuple[Box, ...]


@dataclass(frozen=True)
class LidarRoomProxy(DerivedAsset):
    voxel_m: Positive
    min_opacity: Fraction
    max_scale_m: Positive
    smooth_sigma_voxels: Nonnegative
    iso_density: Positive
    min_component_voxels: PositiveInt
    shell_percentiles: Annotated[tuple[Annotated[float, Bounds(0, 100)], Annotated[float, Bounds(0, 100)]], 'increasing']
    exclude_boxes: tuple[str, ...]


@dataclass(frozen=True)
class LabRoomConfig:
    source: ScanSource
    measured: MeasuredRoom
    registration: Registration
    cart_display: DerivedAsset
    hollow_cart: HollowCart
    lidar_room_proxy: LidarRoomProxy | None  # explicit null disables the room proxy
    background_cleanup: BackgroundEdit


@dataclass(frozen=True)
class ScenePaths:
    """USD prim path conventions, resolved only by sim/usd_paths.py."""

    world: str
    lights: str
    ground: str
    rails: str
    portal: str
    portal_frame: str
    sensors: str
    cart: str
    cart_component: str
    environment: str
    lidar_proxy: str


@dataclass(frozen=True)
class DisplayColors:
    white: Color
    red: Color
    steel: Color
    green: Color
    frame: Color
    rail: Color
    floor: Color
    sensor: dict[SensorType, Color]


@dataclass(frozen=True)
class StageLoad:
    warmup_updates: Unsigned
    timeout_s: Positive


@dataclass(frozen=True)
class PreviewRender:
    scale: Positive
    rt_subframes: PositiveInt
    warmup_updates: Unsigned


@dataclass(frozen=True)
class SceneConfig:
    output: str
    room_splat: bool
    architecture: Literal['single_pass']
    time_codes_per_second: Positive
    max_duration_s: Positive
    ground: bool
    ground_size_xy: tuple[Positive, Positive]
    ground_thickness: Positive
    camera_hidden_paths: tuple[str, ...]
    shadow_excluded_paths: tuple[str, ...]
    dome_light_intensity: Nonnegative
    sun_light_intensity: Nonnegative
    sun_light_rpy_deg: Vec3
    paths: ScenePaths
    display_colors: DisplayColors
    stage_load: StageLoad
    preview: PreviewRender


@dataclass(frozen=True)
class PresentationPreset:
    label: str
    eye: Vec3
    target: Vec3
    focal_mm: Positive
    follow_cart: bool = False  # stationary camera


@dataclass(frozen=True)
class PresentationLive:
    """Live presentation stream (V1): rendered by the simulator during a pass, never an instrument."""

    rate_hz: Positive          # frames per simulated second; rounded to whole timeline updates
    encode_queue: PositiveInt  # frames waiting for JPEG encoding; the oldest is dropped when full
    still_updates: PositiveInt  # renderer updates for a still frame while time stands (paused, idle, view change)


@dataclass(frozen=True)
class PresentationFreeCamera:
    """Free presentation view (orbit / pan / zoom from the viewer, command 'camera'): limits checked by the gateway and
    the simulator. Never an instrument."""

    focal_mm_range: tuple[Positive, Positive]
    distance_m_range: tuple[Positive, Positive]   # eye-target distance
    bounds_min_m: Vec3                             # eye and target inside this portal-frame box
    bounds_max_m: Vec3
    drag_still_updates: PositiveInt                # renderer updates per view change while dragging (time stands)


@dataclass(frozen=True)
class PresentationConfig:
    camera_path: str
    resolution: Resolution
    horizontal_aperture_mm: Positive
    clipping_range_m: Clip
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    default_preset: str
    presets: dict[str, PresentationPreset]
    live: PresentationLive
    free_camera: PresentationFreeCamera


@dataclass(frozen=True)
class ValidationView:
    eye: Vec3
    target: Vec3
    held_out: bool = False  # ordinary comparison view
    focal_mm: Positive | None = None  # inherit cart_validation.focal_mm


@dataclass(frozen=True)
class ReferenceDebris:
    enabled: bool
    below_flange_tolerance: Nonnegative
    low_zone_tolerance: Nonnegative
    wheel_tolerance: Nonnegative


@dataclass(frozen=True)
class CartValidationConfig:
    resolution: Resolution
    horizontal_aperture_mm: Positive
    focal_mm: Positive
    clipping_range: Clip
    warmup_frames: Unsigned
    subframes: PositiveInt
    stage_warmup_updates: Unsigned
    annotator_warmup_updates: Unsigned
    background_steps: Unsigned
    mask_source: Literal['depth', 'difference']
    mask_threshold: Annotated[int, Bounds(0, 255)]
    reference_debris: ReferenceDebris
    views: dict[str, ValidationView]


@dataclass(frozen=True)
class LiveConfig:
    """Loopback transport defaults (seconds). The fusion CLI can wait longer for Isaac startup."""

    host: Loopback = '127.0.0.1'
    port: Annotated[int, Bounds(1, 65535)] = 8765
    queue_scans: PositiveInt = 8
    wait_subscriber_s: Nonnegative = 30.0
    subscriber_poll_s: Positive = 0.05
    connect_poll_s: Positive = 0.2
    connect_timeout_s: Positive = 60.0
    fusion_connect_timeout_s: Positive = 300.0
    connect_attempt_timeout_s: Positive = 5.0
    drain_timeout_s: Positive = 5.0
    queue_frames: PositiveInt = 2
    queue_status: PositiveInt = 4
    control_port: Annotated[int, Bounds(1, 65535)] = 8766


@dataclass(frozen=True)
class GatewayRuntime:
    """Local viewer gateway (gateway/): HTTP + server-sent events for the browser, loopback only."""

    host: Loopback = '127.0.0.1'
    port: Annotated[int, Bounds(1, 65535)] = 8780


@dataclass(frozen=True)
class ProfilingConfig:
    """Opt-in timeline profiler (portal_core/profiling.py; user 2026-12-16: default off, output under wip/).

    Each profiled process (sim, gateway) writes Chrome-trace chunks to <output_dir>/<session>/; tools/profile_report.py
    merges them. Enable with --profile on sim/capture.py, sim/live.py, python -m gateway, or PORTAL_SIM_PROFILING_ENABLED=1.
    Overhead and sampling rates are measured at runtime and recorded in the trace, never assumed."""

    enabled: bool = False
    session: str | None = None                  # None = start time of the process (YYYYmmdd_HHMMSS); gateway passes its own to the simulator it launches
    output_dir: str = 'wip/data/profiles'       # [CHOICE 2026-12-16 user] derived output under wip/, never runs/
    capacity_events: PositiveInt = 200_000      # in-memory ring per process between flushes; oldest dropped and counted when full
    flush_interval_s: Positive = 10.0           # periodic chunk write (a killed process loses at most this much)
    gpu_sample_hz: Nonnegative = 2.0            # nvidia-smi memory/utilisation samples; 0 = off
    gpu_command: str = 'nvidia-smi'
    process_sample_hz: Nonnegative = 2.0        # own CPU % / RSS via psutil when installed; 0 = off


@dataclass(frozen=True)
class RuntimeConfig:
    """Paths are relative to the checkout unless absolute. Seed controls capture noise."""

    gpu_device: Annotated[str, 'warp_device'] = 'cuda:0'
    runs_root: str = DEFAULT_RUNS_ROOT
    output_root: str = DEFAULT_RUNS_ROOT
    lab_assets_root: str = 'assets/lab'
    source_scan_root: str = 'assets/source'
    seed: Unsigned = 42
    live: LiveConfig = LiveConfig()
    gateway: GatewayRuntime = GatewayRuntime()
    profiling: ProfilingConfig = ProfilingConfig()


@dataclass(frozen=True)
class BrowserQueues:
    scan: PositiveInt
    frame: PositiveInt
    fusion: PositiveInt
    status: PositiveInt


@dataclass(frozen=True)
class ViewerBrowser:
    max_points_per_scan: PositiveInt
    min_points_per_scan: PositiveInt
    max_points_per_scan_cap: PositiveInt
    points_per_scan_step: PositiveInt
    queues: BrowserQueues
    keepalive_s: Positive


@dataclass(frozen=True)
class ViewerSpeed:
    choices: Annotated[tuple[Positive, ...], 'nonempty', 'increasing_edges']
    allow_unthrottled: bool


@dataclass(frozen=True)
class ViewerFusion:
    enabled: bool
    background_pass: str | None
    cloud_every_scans: PositiveInt
    cloud_max_points: PositiveInt
    cloud_max_hz: Positive


@dataclass(frozen=True)
class ViewerReplay:
    """Gateway replay (gateway/sources.py ReplaySource): recorded items are prepared ahead on worker threads."""

    prepare_threads: PositiveInt     # PNG decode + display JPEG encode workers (PIL releases the GIL while coding)
    lookahead_items: PositiveInt     # recorded items (scans, frames) prepared ahead of delivery


@dataclass(frozen=True)
class ViewerSimLaunch:
    """Starting / stopping sim/live.py from the viewer through the gateway (gateway/sim_launcher.py)."""

    enabled: bool
    stop_timeout_s: Positive         # after the shutdown command, end the process tree if it is still running
    log_tail_lines: PositiveInt      # last simulator output lines shown in the viewer


HexColor = Annotated[str, 'hex_color']


@dataclass(frozen=True)
class ViewerDisplayColors:
    """Colour-blind-safe sensor and overlay palette for the web viewer (config/viewer.yaml)."""

    lidar_palette: Annotated[tuple[HexColor, ...], 'nonempty']
    fusion_accum: HexColor
    fusion_bbox: HexColor
    rgb: HexColor
    thermal: HexColor
    acoustic: HexColor
    removed_bg: HexColor
    alerts: HexColor
    presentation: HexColor
    coverage: HexColor
    ref_grid: HexColor


@dataclass(frozen=True)
class ViewerCoverage:
    """Display-only vertical-FOV blind-zone annotation settings (angles/heights come from calibration/portal.yaml)."""

    upper_cone_height_m: Positive
    circle_segments: Segments
    fill_alpha: Fraction


@dataclass(frozen=True)
class ViewerSensorFov:
    """Display frustum sizing and FOV caps for the Sensor FOV overlay (config/viewer.yaml)."""

    rgb_depth_m: Positive
    side_depth_m: Positive
    max_hfov_deg: Positive
    max_vfov_deg: Positive
    default_hfov_deg: Positive
    default_vfov_deg: Positive


@dataclass(frozen=True)
class ViewerRgbFrustum:
    """Display-only RGB camera frustum & textured image-plane parameters in Fusion view (config/viewer.yaml)."""

    top_plane_depth_m: Positive
    side_plane_depth_m: Positive
    default_opacity: Fraction
    grid_subdivisions: Annotated[int, Bounds(1, 16)]


@dataclass(frozen=True)
class ViewerDisplayOverlays:
    """Default on/off visibility of 3D projection wireframe and sensor marker overlays (Sim & Fusion; display only)."""

    lidar_fov: bool
    rgb_frustum_outlines: bool
    coverage: bool
    sensor_markers: bool


@dataclass(frozen=True)
class ViewerOrbitPreset:
    """One 3D Fusion-view camera button (display only; the target is the fused cart box centre)."""

    name: Annotated[str, 'identifier']
    label: str
    yaw_deg: Annotated[float, Bounds(-180.0, 180.0)]
    pitch_deg: Annotated[float, Bounds(-85.0, 85.0)]
    dist_m: Positive


@dataclass(frozen=True)
class ViewerUncolouredStyle:
    """Display-only style for fused voxels with no camera colour observation (dark & semi-transparent)."""

    color: HexColor
    opacity: Fraction
    point_size_px: Annotated[float, Bounds(0.5, 8.0)]


@dataclass(frozen=True)
class ViewerThermalDisplay:
    """Display-only M3 thermal layer defaults and styling (palette/range come from sensors.thermal.preview)."""

    cloud_layer_default: bool
    hotspots_default: bool
    preview_in_sim_default: bool
    frustum_outlines_default: bool
    default_opacity: Fraction
    unobserved_color: HexColor
    unobserved_opacity: Fraction
    unobserved_point_size_px: Annotated[float, Bounds(0.5, 8.0)]
    hotspot_color: HexColor
    placeholder_temperatures: bool


@dataclass(frozen=True)
class ViewerDisplay:
    """Tunable display thresholds and layer defaults for the unified Fusion View."""

    alignment_warn_s: Positive
    max_background_points: PositiveInt
    range_color_m: Annotated[tuple[Nonnegative, Positive], 'increasing']
    intensity_color_range: Annotated[tuple[Nonnegative, Positive], 'increasing']
    fusion_bbox_fill_alpha: Fraction
    sensor_fov: ViewerSensorFov
    coverage: ViewerCoverage
    rgb_frustum: ViewerRgbFrustum
    overlays: ViewerDisplayOverlays
    orbit_presets: Annotated[tuple[ViewerOrbitPreset, ...], 'nonempty']
    uncoloured: ViewerUncolouredStyle
    thermal: ViewerThermalDisplay
    colors: ViewerDisplayColors


@dataclass(frozen=True)
class ViewerProfilePanel:
    """性能 page (2026-12-16): rolling-window profiler statistics computed by the simulator and the gateway
    (portal_core/profile_live.py) and only drawn by the viewer. Requires a profiling session (runtime.profiling)."""

    window_s: Positive               # statistics and the per-update chart cover the last window_s of wall time
    publish_hz: Positive             # simulator snapshot refresh (in status) and gateway 'profile' event rate
    stale_after_s: Positive          # no 'profile' event for this long: the page shows the data as stale / not recording
    step_warn_p95_ms: Positive       # step p95 above this is highlighted
    latency_warn_p95_ms: Positive    # an end-to-end delay p95 above this is highlighted
    max_series_points: PositiveInt   # steps sent per snapshot for the chart (newest kept)
    stack_colors: dict[str, HexColor]   # one colour per profile_live.STACK_KEYS part of an update
    segment_colors: dict[str, HexColor]   # one colour per profile_live.SEGMENT_KEYS end-to-end delay segment


@dataclass(frozen=True)
class ViewerConfig:
    """Live/replay viewer (gateway/, viewer/, sim/live_session.py). Rates are wall-clock unless named sim."""

    status_hz: Positive
    rtf_window_s: Positive
    rate_window_s: Positive
    stale_after_s: Positive
    control_ack_timeout_s: Positive
    browser: ViewerBrowser
    speed: ViewerSpeed
    fusion: ViewerFusion
    replay: ViewerReplay
    sim_launch: ViewerSimLaunch
    display: ViewerDisplay
    profile_panel: ViewerProfilePanel


@dataclass(frozen=True)
class PartTemperature:
    name: Annotated[str, 'identifier']
    normal_c: float
    emissivity: Annotated[float, Bounds(0, 1, strict_minimum=True)]


@dataclass(frozen=True)
class CartPartTemperature(PartTemperature):
    match: Annotated[tuple[str, ...], 'nonempty']


@dataclass(frozen=True)
class StaticPartTemperature(PartTemperature):
    scene_path: str


@dataclass(frozen=True)
class BackgroundTemperature:
    normal_c: float
    emissivity: Annotated[float, Bounds(0, 1, strict_minimum=True)]


@dataclass(frozen=True)
class FaultType:
    parts: Annotated[tuple[str, ...], 'nonempty']
    delta_c: Annotated[tuple[Positive, Positive], 'increasing']


@dataclass(frozen=True)
class FaultBatch:
    passes: PositiveInt
    types: Annotated[tuple[Literal['hot_bearing', 'hot_wheel'], ...], 'nonempty']
    sides: Annotated[tuple[Side, ...], 'nonempty']
    axles: Annotated[tuple[Annotated[int, Bounds(1)], ...], 'nonempty']
    healthy_passes: Unsigned


@dataclass(frozen=True)
class TemperaturesConfig:
    """config/temperatures.yaml: generation-side thermal truth (fusion/ and gateway/ never read it)."""

    ambient_c: float
    background: BackgroundTemperature
    cart_parts: Annotated[tuple[CartPartTemperature, ...], 'nonempty']
    static_parts: tuple[StaticPartTemperature, ...]
    faults: dict[Literal['hot_bearing', 'hot_wheel'], FaultType]
    batch: FaultBatch
