"""Data contracts shared by capture, fusion, evaluation and the backend. No Isaac Sim imports.

  config/       typed configuration (the only YAML reader)
  runs/         layout of a recorded pass: observation reader (manifest allowlist), writer, truth names
  sensors/      per-modality contracts: LiDAR device profile, RGB hardware, thermal radiometry, image streams
  calibration/  pinhole camera model, presentation camera records, tracked sensor-frame baseline
  live/         live channel, control commands and state machine, measured rates
  profiling/    opt-in timeline profiler
  simulator_cli.py  command-line contract of the simulator entry points

Run layout (PROJECT_SPEC "数据格式", SENSOR_FUSION §4):
  runs/<pass_id>/manifest.json
  runs/<pass_id>/lidar_<side>/<t_start>.npy   structured LIDAR_DTYPE, sensor frame, t = pass-relative float64 s
  runs/<pass_id>/lidar_<side>/scans.json      per-scan index
  runs/<pass_id>/truth/                       evaluation / generation only; never opened by observation readers
"""
from portal_core.live import LivePublisher, LiveSource  # noqa: F401
from portal_core.runs.reader import LIDAR_DTYPE, OBSERVATION_MANIFEST_KEYS, Run  # noqa: F401
from portal_core.runs.writer import RunWriter  # noqa: F401
from portal_core.sensors.lidar import LidarProfile, select_mask, select_points, sensor_to_portal  # noqa: F401
