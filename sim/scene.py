"""Build the lab rail-cart inspection portal scene -> assets/portal_scene.usd (+ .json sidecar).

World frame = portal frame: origin = portal section x track centreline, z = 0 rail top, +X along track (cart travel direction: capture.pass x_start -> x_end), +Y left.
Prim roots come from config/scene/scene.yaml `paths` (defaults shown):

  /World/Lights                      dome + sun
  /World/Portal/sensors/<id>         sensor frame Xforms for sensors.yaml instances (portal_sim:frame_id)
        body                         placeholder housing (occluder / clearance checks)
        camera                       USD Camera for rgb / thermal types (looks along body +X)
  /World/Cart                        cart Xform (kinematic; translate x = cart position)
        test/...                     reference to the frozen cart asset (portal.yaml cart.asset);
                                     --rebuild-cart regenerates it from config/subjects/cart_model.yaml + scene_builder/cart/
  /World/Environment                 lab-room splat with the cart hollowed out, moved into the portal frame
        room, ReferenceCameras       (the colleague's capture cameras, for validation renders)
  /World/RoomUnified/room            the one room mesh (assets/environments/projectroom/room_unified.usdc): LiDAR reflector, robot
                                     collider and clearance geometry, hidden from cameras. Since 2026-12-18 it
                                     also carries the floor, the rails and the portal frame, which used to be
                                     generated prims of their own; lab_room.room_unified.groups names them.
  /World/Presentation/camera         audience camera for the live dashboard (config/ui/presentation.yaml), not a sensor
  Fixed single-pass composition; cart-only GS is an offline reference.

Run:  & "$env:ISAAC_SIM_DIR\\python.bat" sim\\scene.py [--rebuild-gs] [--rebuild-cart] [--no-preview]
The preview renders the fixed scene from RGB, thermal and presentation cameras to preview/final_scene/.
These are static RGB/semantic checks, not temperature synthesis or nine-stream acquisition.
Importing this file has no side effects; the build code lives in the sim/scene_builder/ package.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rebuild-gs", action="store_true", help="force regeneration of the derived splat files")
    ap.add_argument("--rebuild-cart", action="store_true",
                    help="regenerate the cart from config/subjects/cart_model.yaml + sim/scene_builder/cart/ and overwrite the frozen "
                         "asset (portal.yaml cart.asset); default: reference the frozen asset unchanged")
    ap.add_argument("--no-preview", action="store_true", help="skip the smoke-test renders")
    ap.add_argument("--preview-scale", type=float, help="override scene.preview.scale (resolution = sensor x scale)")
    ap.add_argument("--rt-subframes", type=int, help="override scene.preview.rt_subframes")
    ap.add_argument("--warmup-updates", type=int, help="override scene.preview.warmup_updates")
    args, _unknown = ap.parse_known_args(argv)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    # Configuration, output locations and the calibration baseline are validated before Isaac Sim starts.
    from portal_core.config import load_config
    from sim import runtime
    from sim.scene_builder.context import make_context

    ctx = make_context(ROOT, load_config(), rebuild_cart=args.rebuild_cart, rebuild_gs=args.rebuild_gs)
    pv = ctx.scene["preview"]
    options = dict(preview=not args.no_preview,
                   preview_scale=pv["scale"] if args.preview_scale is None else args.preview_scale,
                   rt_subframes=pv["rt_subframes"] if args.rt_subframes is None else args.rt_subframes,
                   warmup_updates=pv["warmup_updates"] if args.warmup_updates is None else args.warmup_updates)
    app = runtime.start_app()

    def body():
        from sim.scene_builder import build  # needs pxr: import after Kit has started
        build.run(app, ctx, **options)

    return runtime.run_and_close(app, body)


if __name__ == "__main__":
    sys.exit(main())
