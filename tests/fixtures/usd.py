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


def load_physx_schema():
    """Import pxr.PhysxSchema without starting Kit. Returns the module, or None when unavailable.

    PhysxSchema is not part of omni.usd.libs: it ships in its own extension (omni.usd.schema.physx), so
    load_pxr() alone does not provide it. Needed by anything that authors PhysX scene settings.

    **Call this before anything in the process touches UsdPhysics.** The USD schema registry is populated once,
    by whichever schema library first asks it for a type; if UsdPhysics gets there first -- composing a robot
    asset is enough -- registering the PhysX schema afterwards leaves PhysxSceneAPI unregistered and applying it
    raises. Calling it at module import time, before the tests run, is the reliable order.
    """
    if load_pxr() is None:
        return None
    extscache = Path(sys.executable).resolve().parents[2] / 'extscache'
    exts = sorted(extscache.glob('omni.usd.schema.physx-*')) if extscache.is_dir() else []
    if exts:
        ext = exts[0]
        if hasattr(os, 'add_dll_directory') and (ext / 'bin').is_dir():
            os.add_dll_directory(str(ext / 'bin'))
        if str(ext) not in sys.path:
            sys.path.insert(0, str(ext))
            # pxr is a namespace package whose submodule search path is cached on first import, so a later
            # sys.path entry is not picked up on its own: extend it explicitly. Without this the import works or
            # fails depending on which test imported pxr first.
            import pxr
            if hasattr(pxr, '__path__') and str(ext / 'pxr') not in list(pxr.__path__):
                pxr.__path__.append(str(ext / 'pxr'))
    try:
        from pxr import PhysxSchema
    except ImportError:
        return None
    # Importing the module is not enough: without Kit nothing has registered the schema types, and applying an
    # API raises "not correctly registered with the UsdSchemaRegistry".
    #
    # The shipped plugInfo.json declares LibraryPath "../../libusd.dll", which only resolves inside Kit's own
    # layout; in extscache the code lives in bin/physxSchema.dll, so registering the resources directory as-is
    # gives a plugin that is found but cannot be loaded ("Failed to load plugin 'physxSchema'"). Register a copy
    # with the library path corrected instead. Registering twice is harmless.
    if not exts:
        return PhysxSchema
    from pxr import Plug
    resources = exts[0] / 'plugins' / 'PhysxSchema' / 'resources'
    library = exts[0] / 'bin' / 'physxSchema.dll'
    if not (resources / 'plugInfo.json').is_file() or not library.is_file():
        return PhysxSchema
    import json
    import tempfile
    patched = Path(tempfile.gettempdir()) / 'portal_sim_physx_schema' / 'resources'
    if not (patched / 'plugInfo.json').is_file():
        patched.mkdir(parents=True, exist_ok=True)
        # USD's plugInfo format allows leading '#' comment lines, which json.loads rejects.
        text = (resources / 'plugInfo.json').read_text(encoding='utf-8')
        body = ''.join(line for line in text.splitlines(keepends=True) if not line.lstrip().startswith('#'))
        info = json.loads(body)
        for plugin in info.get('Plugins', []):
            plugin['LibraryPath'] = str(library)
            plugin['ResourcePath'] = str(resources)
        (patched / 'plugInfo.json').write_text(json.dumps(info), encoding='utf-8')
    registry = Plug.Registry()
    registry.RegisterPlugins(str(patched))
    # Registering makes the types findable but does not load the library, and outside Kit nothing loads it
    # lazily: without this, applying an API still reports the schema as unregistered.
    from pxr import Usd
    schema_type = registry.FindDerivedTypeByName(Usd.SchemaBase, 'PhysxSchemaPhysxSceneAPI')
    plugin = registry.GetPluginForType(schema_type) if schema_type else None
    if plugin is not None and not plugin.isLoaded:
        plugin.Load()
    return PhysxSchema
