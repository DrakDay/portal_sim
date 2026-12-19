"""The pure helpers of sim/acquisition/lidar/raycast.py, importable without warp.

raycast.py imports warp at module level, and warp only loads inside Kit. The transform helpers sit above
the first warp use, so the head of the file can be compiled on its own. Shared by the tests of the posed
body transform and of the mission's pose track.
"""
from __future__ import annotations

import sys
from pathlib import Path

from tests.fixtures.usd import load_pxr

ROOT = Path(__file__).resolve().parents[2]


def raycast_transforms():
    """-> (rays_into_body, normals_into_world), without pulling in warp."""
    load_pxr()          # raycast.py imports pxr at module level; this makes it importable outside Kit
    src = (ROOT / 'sim' / 'acquisition' / 'lidar' / 'raycast.py').read_text(encoding='utf-8')
    head = src[:src.index('@wp.kernel')].replace('import warp as wp', '')
    module = type(sys)('raycast_helpers')
    exec(compile(head, 'raycast.py', 'exec'), module.__dict__)
    return module.rays_into_body, module.normals_into_world
