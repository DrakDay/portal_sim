"""Open the generated production scene in the Isaac Sim desktop UI.

Collision/LiDAR proxy meshes listed in config/scene/scene.yaml camera_hidden_paths carry
primvars:hideForCamera, which offline renders honour but the interactive viewport may not.
For viewing they are made invisible in the session layer only: the scene file is not
modified, and the setting is gone when the window closes. Pass --show-proxies to keep them.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    sys.path.insert(0, str(ROOT))
    from portal_core.config import load_config
    from sim import runtime

    scene = load_config().scene
    app = runtime.start_app(headless=False)

    def view():
        from pxr import Usd, UsdGeom
        stage = runtime.open_stage(app, ROOT / scene.output, wait=False)
        if '--show-proxies' not in sys.argv:
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for p in scene.camera_hidden_paths:
                    prim = stage.GetPrimAtPath(p)
                    if prim.IsValid():
                        UsdGeom.Imageable(prim).MakeInvisible()
            print('Viewer: proxy meshes hidden in session layer only:', ', '.join(scene.camera_hidden_paths), flush=True)
        print('Scene viewer only: sensor streams NOT CAPTURED.', flush=True)
        while app.is_running():
            app.update()

    return runtime.run_and_close(app, view)


if __name__ == '__main__':
    sys.exit(main())
