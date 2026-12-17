"""Fusion algorithms. Inputs come only through portal_core readers: no truth, no Isaac Sim, no simulator imports.

  online.py      the per-scan pipeline (OnlineLidarFusion); start reading here
  lidar/         stages 1-7: device profile, background, motion, accumulation (+ a diagnostic scan merge)
  rgb/           stage 8: RGB colouring of the cart voxels
  thermal/       stage 9: thermal mapping and candidate hotspots
  decision.py    stage 10: hotspots -> Alert JSON
  projection.py  camera projection, occlusion and sampling shared by rgb/ and thermal/
  voxel_grid.py  packed voxel keys and dense occupancy shared by every stage
  compute/       where a kernel runs: NumPy reference, NVIDIA Warp, and the dispatch between them
"""
