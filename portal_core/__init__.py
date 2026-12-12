"""Data contracts shared by capture, fusion, evaluation and the viewer. No Isaac Sim imports.

Run layout (PROJECT_SPEC "数据格式", SENSOR_FUSION §4):
  runs/<pass_id>/manifest.json
  runs/<pass_id>/lidar_<side>/<t_start>.npy   structured LIDAR_DTYPE, sensor frame, t = pass-relative float64 s
  runs/<pass_id>/lidar_<side>/scans.json      per-scan index
  runs/<pass_id>/truth/                       evaluation / generation only; never opened by observation readers
"""
from .run_io import LIDAR_DTYPE, Run, OBSERVATION_MANIFEST_KEYS  # noqa: F401
from .writer import RunWriter  # noqa: F401
from .lidar import LidarProfile, select_mask, select_points, sensor_to_portal  # noqa: F401
from .live import LivePublisher, LiveSource  # noqa: F401
