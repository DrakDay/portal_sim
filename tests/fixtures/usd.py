"""pxr without starting Kit, for tests that author USD in memory."""
from __future__ import annotations

import os
import sys
from pathlib import Path


def load_pxr():
    """Import pxr without starting Kit (uses Isaac Sim's bundled omni.usd.libs when present)."""
    try:
        from pxr import Sdf, Usd, UsdGeom, UsdLux
        return Sdf, Usd, UsdGeom, UsdLux
    except ModuleNotFoundError:
        extscache = Path(sys.executable).resolve().parents[2] / 'extscache'
        libs = sorted(extscache.glob('omni.usd.libs-*')) if extscache.is_dir() else []
        if not libs:
            return None
        lib = libs[0]
        if hasattr(os, 'add_dll_directory') and (lib / 'bin').is_dir():
            os.add_dll_directory(str(lib / 'bin'))
        if str(lib) not in sys.path:
            sys.path.insert(0, str(lib))
        from pxr import Sdf, Usd, UsdGeom, UsdLux
        return Sdf, Usd, UsdGeom, UsdLux
