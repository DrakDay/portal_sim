"""Builds assets/portal_scene.usd, the one stage every pass runs on. Entry point: sim/scene.py.

  build.py                orchestration: derived assets, composition, checks, export, preview
  context.py              inputs resolved before Isaac Sim starts (configuration, output paths, prim paths)
  export.py               scene layer, layer metadata, frozen-cart export, JSON sidecar
  checks.py               clearance against the swept envelope, single-cart composition, dimensions
  preview.py              static check renders of the finished stage (needs Kit)
  environment/            lab background: derived 3DGS splats, LiDAR room proxy, lights
  track.py                floor and rails
  portal/                 arch frame, instrument mounts, instrument frames / housings / cameras
  cart/                   the mesh cart: generator and the frozen asset the scene references
  presentation_camera.py  audience camera (never an instrument)
  visibility.py           what cameras and light shadows see
  authoring/              prim path convention, geometry maths, USD prim helpers
"""
