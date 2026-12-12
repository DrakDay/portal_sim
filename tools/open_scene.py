"""Open the generated production scene in the Isaac Sim desktop UI.

Collision/LiDAR proxy meshes listed in portal.yaml scene.camera_hidden_paths carry
primvars:hideForCamera, which offline renders honour but the interactive viewport may not.
For viewing they are made invisible in the session layer only: the scene file is not
modified, and the setting is gone when the window closes. Pass --show-proxies to keep them.
"""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core.config import load_config

SCENE = load_config().portal.scene
from isaacsim import SimulationApp
app = SimulationApp({'headless': False})
from isaacsim.core.experimental.utils.stage import open_stage
from pxr import Usd, UsdGeom
import omni.usd
ok, _ = open_stage(str(ROOT / SCENE.output))
if not ok:
    app.close(exit_code=1)
if '--show-proxies' not in sys.argv:
    stage = omni.usd.get_context().get_stage()
    paths = SCENE.camera_hidden_paths
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for p in paths:
            prim = stage.GetPrimAtPath(p)
            if prim.IsValid():
                UsdGeom.Imageable(prim).MakeInvisible()
    print('Viewer: proxy meshes hidden in session layer only:', ', '.join(paths), flush=True)
print('Scene viewer only: seven sensor streams NOT CAPTURED.', flush=True)
while app.is_running():
    app.update()
app.close()
