"""M3 thermal contract (SENSOR_FUSION "M3 thermal contract"): radiometric encoding, intrinsics, message validators and
part association. Pure (numpy + Pillow), no Isaac, no truth access: shared by sim/ (writer side), fusion/ (T4),
backend/ and the viewer tests.

Units: temperatures in degrees Celsius (float), recorded pixels in kelvin steps (uint16), times in float64 pass-relative
seconds, lengths in metres.
"""
from __future__ import annotations

import base64
import io
import math

import numpy as np

from portal_core.calibration.pinhole import camera_intrinsics, undistort_normalized

KIND = 'thermal'
ENCODING = 'png16_kelvin'            # recorded frame: 16-bit grey PNG, raw = round(T_kelvin / kelvin_per_lsb)
KELVIN_OFFSET_C = 273.15
UNIT = 'C'
GRID_DTYPE = '<f2'                   # radiometric preview grid: little-endian float16 deg C, row-major (height, width)

# Entry fields of one thermal frame (recorded frames.json entries and live/gateway frame entries).
FRAME_ENTRY_KEYS = ('generation', 'epoch', 'pass_id', 'stream', 'instrument', 'kind', 'seq', 'sim_t', 'raw_sim_t',
                    'reference_time', 'width', 'height', 'encoding', 'kelvin_per_lsb')
LIVE_ENTRY_KEYS = FRAME_ENTRY_KEYS + ('camera', 'palette', 'range_c', 'radiometric', 'rendered_wall')
GRID_KEYS = ('width', 'height', 'dtype', 'unit', 'b64')
THERMAL_LAYER_KEYS = ('unit', 'stat', 'temperature_b64', 'p90_b64', 'observed_b64', 'observations_b64', 'range_c',
                      'hotspots', 'streams')
HOTSPOT_KEYS = ('id', 'side', 'centroid_cart_m', 'bbox_cart_m', 'centroid_rel_m', 'n_voxels', 't_peak_c', 't_stat_c',
                't_reference_c', 'delta_c', 'part', 'part_distance_m', 'evidence', 'state')
# Additive keys (readers must accept their absence in older recordings): part_candidates = other nominal parts whose
# volume also contains the centroid (or within max_part_distance_m), [{name, distance_m, centre_distance_m}].
HOTSPOT_OPTIONAL_KEYS = ('part_candidates',)


# ---- radiometric encoding ------------------------------------------------------------------------------------------
def celsius_to_raw(t_c, kelvin_per_lsb: float) -> np.ndarray:
    """deg C -> uint16 raw (round to nearest step, saturate to 0..65535; NaN -> 0)."""
    t = np.asarray(t_c, dtype=np.float64)
    raw = np.rint((t + KELVIN_OFFSET_C) / kelvin_per_lsb)
    return np.clip(np.nan_to_num(raw, nan=0.0), 0, 65535).astype(np.uint16)


def raw_to_celsius(raw, kelvin_per_lsb: float) -> np.ndarray:
    return np.asarray(raw, dtype=np.float64) * kelvin_per_lsb - KELVIN_OFFSET_C


def encode_png16(raw: np.ndarray, compress_level: int = 6) -> bytes:
    """Lossless 16-bit grey PNG of an (H, W) uint16 array."""
    from PIL import Image
    a = np.ascontiguousarray(raw)
    if a.dtype != np.uint16 or a.ndim != 2:
        raise ValueError(f'thermal PNG needs an (H, W) uint16 array, got {a.dtype} {a.shape}')
    out = io.BytesIO()
    Image.fromarray(a).save(out, 'PNG', compress_level=int(compress_level))
    return out.getvalue()


def decode_png16(data: bytes) -> np.ndarray:
    from PIL import Image
    image = Image.open(io.BytesIO(data))
    if image.mode not in ('I;16', 'I;16B', 'I;16L', 'I'):
        raise ValueError(f'thermal PNG must be 16-bit grey, got mode {image.mode}')
    a = np.asarray(image)
    return a.astype(np.uint16) if a.dtype != np.uint16 else a


def radiometric_grid(t_c: np.ndarray, size) -> dict:
    """Preview grid for cursor readout: block-mean downsample of a deg C image to size (width, height), float16."""
    t = np.asarray(t_c, dtype=np.float64)
    gw, gh = (int(v) for v in size)
    h, w = t.shape
    if h % gh or w % gw:
        raise ValueError(f'image {w}x{h} is not a multiple of the grid {gw}x{gh}')
    grid = t.reshape(gh, h // gh, gw, w // gw).mean(axis=(1, 3)).astype(GRID_DTYPE)
    return dict(width=gw, height=gh, dtype=GRID_DTYPE, unit=UNIT, b64=base64.b64encode(grid.tobytes()).decode('ascii'))


def decode_grid(grid: dict) -> np.ndarray:
    missing = [k for k in GRID_KEYS if k not in grid]
    if missing or grid['dtype'] != GRID_DTYPE or grid['unit'] != UNIT:
        raise ValueError(f'radiometric grid: missing {missing} or wrong dtype/unit')
    a = np.frombuffer(base64.b64decode(grid['b64']), dtype=GRID_DTYPE)
    return a.reshape(int(grid['height']), int(grid['width'])).astype(np.float32)


def colourise(t_c: np.ndarray, range_c, stops) -> np.ndarray:
    """deg C image -> (H, W, 3) uint8 over the fixed range (display only; NaN -> the cold end).
    stops: sensors.thermal.palettes[<palette>] ([t, R, G, B]; the viewer interpolates the same table)."""
    stops = np.asarray(stops, dtype=np.float64)
    if stops.ndim != 2 or stops.shape[1] != 4 or len(stops) < 2:
        raise ValueError('thermal palette needs [t, R, G, B] stops')
    lo, hi = float(range_c[0]), float(range_c[1])
    u = np.clip((np.nan_to_num(np.asarray(t_c, dtype=np.float64), nan=lo) - lo) / (hi - lo), 0.0, 1.0)
    out = np.stack([np.interp(u, stops[:, 0], stops[:, c]) for c in (1, 2, 3)], axis=-1)
    return np.floor(out + 0.5).astype(np.uint8)              # JavaScript Math.round, as the viewer


# ---- optics --------------------------------------------------------------------------------------------------------
def _radial(r2: float, d: dict) -> float:
    return 1.0 + r2 * (d['k1'] + r2 * (d['k2'] + r2 * d['k3']))


def thermal_intrinsics(resolution, fov_deg, distortion: dict, horizontal_aperture_mm: float) -> dict:
    """Intrinsics of a wide lens given its spec FOV and OpenCV distortion: fx (= fy) maps the image's horizontal edge
    (W/2 px) to the spec half-HFOV through the distortion model. vfov_deg is what the model implies at the vertical
    edge (config validation compares it with fov_deg[1])."""
    w, h = (int(v) for v in resolution)
    xe = math.tan(math.radians(fov_deg[0]) / 2)
    d = {k: float(distortion[k]) for k in ('k1', 'k2', 'p1', 'p2', 'k3')}
    xd = xe * _radial(xe * xe, d)                      # on the horizontal axis (y = 0) tangential terms add p2*2x^2
    xd += d['p2'] * 3 * xe * xe
    fx = (w / 2) / xd
    intr = camera_intrinsics(w, h, fx * horizontal_aperture_mm / w, horizontal_aperture_mm)
    intr['distortion'] = dict(distortion)
    yu = undistort_normalized(0.0, (h / 2) / fx, d)[1]
    intr['hfov_deg'] = float(fov_deg[0])
    intr['vfov_deg'] = math.degrees(2 * math.atan(abs(yu)))
    return intr


def thermal_camera_parameters(sensors: dict, instance: dict) -> dict:
    """Thermal type block + derived optics for scene, capture and gateway (resolution, aperture, focal, FOV)."""
    params = dict(sensors[instance['type']])
    if params['recording']['format'] != ENCODING:
        raise ValueError(f"sensors.thermal.recording.format: expected {ENCODING}")
    ha = sensors['camera_defaults']['horizontal_aperture_mm']
    intr = thermal_intrinsics(params['resolution'], params['fov_deg'], params['distortion'], ha)
    params.update(horizontal_aperture_mm=ha, focal_mm=intr['focal_mm'], hfov_deg=intr['hfov_deg'], vfov_deg=intr['vfov_deg'])
    return params


# ---- message contracts ---------------------------------------------------------------------------------------------
def _require_keys(obj: dict, keys, what: str) -> None:
    missing = [k for k in keys if k not in obj]
    if missing:
        raise ValueError(f'{what}: missing {missing}')


def validate_frame_entry(entry: dict, *, live: bool = False) -> None:
    """Recorded (frames.json) or live thermal frame entry."""
    _require_keys(entry, LIVE_ENTRY_KEYS if live else FRAME_ENTRY_KEYS, 'thermal frame entry')
    if entry['kind'] != KIND or entry['encoding'] != ENCODING:
        raise ValueError('thermal frame entry: kind must be thermal and encoding png16_kelvin')
    if not math.isfinite(float(entry['sim_t'])) or entry['kelvin_per_lsb'] <= 0:
        raise ValueError('thermal frame entry: sim_t must be finite and kelvin_per_lsb positive')
    if live:
        if not isinstance(entry['palette'], str) or not entry['palette'] or not entry['range_c'][0] < entry['range_c'][1]:
            raise ValueError('thermal live entry: unknown palette or non-increasing range_c')
        decode_grid(entry['radiometric'])


def validate_hotspot(h: dict) -> None:
    _require_keys(h, HOTSPOT_KEYS, 'thermal hotspot')
    if h['side'] not in ('left', 'right') or h['state'] != 'candidate' or h['n_voxels'] < 1:
        raise ValueError('thermal hotspot: side left|right, state candidate, n_voxels >= 1')
    if (h['part'] is None) != (h['part_distance_m'] is None):
        raise ValueError('thermal hotspot: part and part_distance_m are both set or both null')
    _require_keys(h['evidence'], ('streams', 'frame_seqs', 't_first', 't_last'), 'thermal hotspot evidence')
    _require_keys(h['bbox_cart_m'], ('min', 'max'), 'thermal hotspot bbox_cart_m')
    for c in h.get(HOTSPOT_OPTIONAL_KEYS[0]) or []:                 # additive (2026-12-14): alternative parts
        _require_keys(c, ('name', 'distance_m', 'centre_distance_m'), 'thermal hotspot part candidate')


def validate_thermal_layer(layer: dict, n_points: int) -> None:
    """fusion_cloud.thermal: per-point arrays aligned with the cloud's points (same order and length)."""
    _require_keys(layer, THERMAL_LAYER_KEYS, 'thermal layer')
    if layer['unit'] != UNIT or layer['stat'] not in ('median',):
        raise ValueError('thermal layer: unit C and stat median')
    sizes = dict(temperature_b64=4, p90_b64=4, observed_b64=1, observations_b64=2)
    for key, item in sizes.items():
        if len(base64.b64decode(layer[key])) != n_points * item:
            raise ValueError(f'thermal layer {key}: expected {n_points} values')
    for h in layer['hotspots']:
        validate_hotspot(h)


def decode_thermal_layer(layer: dict) -> dict:
    """Arrays of a thermal layer: temperature (float32 deg C, NaN = unobserved), p90, observed (bool), observations."""
    return dict(temperature=np.frombuffer(base64.b64decode(layer['temperature_b64']), '<f4'),
                p90=np.frombuffer(base64.b64decode(layer['p90_b64']), '<f4'),
                observed=np.frombuffer(base64.b64decode(layer['observed_b64']), np.uint8).astype(bool),
                observations=np.frombuffer(base64.b64decode(layer['observations_b64']), '<u2'))


def encode_thermal_layer(temperature, p90, observed, observations, *, range_c, hotspots, streams) -> dict:
    """Builder used by fusion (T4) and by synthetic fixtures for the viewer (T5)."""
    b64 = lambda a, dt: base64.b64encode(np.ascontiguousarray(a, dtype=dt).tobytes()).decode('ascii')  # noqa: E731
    return dict(unit=UNIT, stat='median', temperature_b64=b64(temperature, '<f4'), p90_b64=b64(p90, '<f4'),
                observed_b64=b64(observed, np.uint8), observations_b64=b64(np.minimum(observations, 65535), '<u2'),
                range_c=[float(range_c[0]), float(range_c[1])], hotspots=list(hotspots), streams=list(streams))


def associate_part_candidates(centroid_rel_m, nominal_parts, max_distance_m: float):
    """Part association of a hotspot centroid (decision D8, user rule 2026-12-14).

    centroid_rel_m: cart frame with X relative to the cart centre (contract). Nominal part volumes are spheres and can
    overlap (a bearing sphere lies inside the wheel hub). If the centroid lies inside one or more spheres, the part
    with the nearest centre is chosen (ties: smaller sphere first), so a centroid inside the bearing volume is the
    bearing; the other containing parts are alternative candidates. Otherwise the part with the nearest sphere surface
    within max_distance_m is chosen and other parts within max_distance_m are candidates.
    Returns (part, distance_to_surface_m, candidates); candidates = [{name, distance_m, centre_distance_m}], best first."""
    c = np.asarray(centroid_rel_m, dtype=np.float64)
    rows = []
    for p in nominal_parts:
        centre = float(np.linalg.norm(c - np.asarray(p['xyz_m'], dtype=np.float64)))
        radius = float(p['radius_m'])
        rows.append(dict(name=p['name'], distance_m=max(0.0, centre - radius), centre_distance_m=centre,
                         inside=centre <= radius, radius=radius))
    inside = sorted((r for r in rows if r['inside']), key=lambda r: (r['centre_distance_m'], r['radius'], r['name']))
    if inside:
        ranked = inside
    else:
        ranked = sorted((r for r in rows if r['distance_m'] <= max_distance_m),
                        key=lambda r: (r['distance_m'], r['centre_distance_m'], r['name']))
    if not ranked:
        return None, None, []
    best = ranked[0]
    cands = [dict(name=r['name'], distance_m=r['distance_m'], centre_distance_m=r['centre_distance_m']) for r in ranked[1:]]
    return best['name'], best['distance_m'], cands


def associate_part(centroid_rel_m, nominal_parts, max_distance_m: float) -> tuple[str | None, float | None]:
    """(part, distance_to_surface_m) of associate_part_candidates."""
    part, dist, _ = associate_part_candidates(centroid_rel_m, nominal_parts, max_distance_m)
    return part, dist


def live_frame(entry: dict, t_c: np.ndarray, calibration: dict, preview: dict, rendered_wall: float,
               stops, *, with_jpeg: bool = True) -> tuple[dict, bytes]:
    """Live channel thermal frame (contract "Live (D6)"): entry with LIVE_ENTRY_KEYS + the palette preview JPEG.
    preview: sensors.thermal.preview (palette, range_c, jpeg_quality, grid); stops: palettes[preview.palette].
    Used by sim capture and gateway replay.

    `with_jpeg=False` builds a frame carrying the radiometric grid but no palette picture: one for
    fusion, which reads temperatures, on an update where the browser is not due a preview. The
    temperatures are the point of the frame and are always present; the JPEG is the expensive part and
    only the display needs it (2026-12-18, after a live run fed fusion half its thermal frames and
    missed the injected hot bearing).
    """
    from portal_core.sensors.image_stream import encode_jpeg
    jpeg = encode_jpeg(colourise(t_c, preview['range_c'], stops), preview['jpeg_quality']) if with_jpeg else b''
    h, w = np.asarray(t_c).shape
    out = dict(entry, camera=calibration, width=int(w), height=int(h), palette=preview['palette'],
               range_c=list(preview['range_c']), rendered_wall=rendered_wall,
               radiometric=radiometric_grid(t_c, preview['grid']), jpeg_bytes=len(jpeg))
    if not with_jpeg:
        out['preview'] = False          # the viewer skips it; fusion reads `radiometric` either way
    return out, jpeg


def preview_every(fps: float, rate_hz: float) -> int:
    """Live/replay thermal preview stride: every n-th recorded frame (seq % n == 0) is published (contract D6)."""
    return max(1, round(float(fps) / float(rate_hz)))


def preview_hz(fps: float, rate_hz: float) -> float:
    """Rate actually delivered on the live channel / gateway replay (meta streams.<thermal>.preview_hz)."""
    return float(fps) / preview_every(fps, rate_hz)


def preview_streams(devices: dict) -> dict:
    """Meta streams entries for a live channel: kind per device, plus preview_hz for thermal (from the device profile)."""
    out = {}
    for k, v in devices.items():
        out[k] = dict(kind=v['kind'])
        if v['kind'] == KIND:
            prof = v['profile']
            out[k]['preview_hz'] = preview_hz(prof['fps'], prof['preview']['rate_hz'])
    return out
