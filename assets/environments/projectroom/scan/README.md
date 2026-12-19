# MILPJRoom — Isaac Sim visual GS asset

Model: `ssim-1024-depth-005-1m-best`. Open `scene.usda` in Isaac Sim (File > Open), then select
`/World/ReferenceCameras/Point01/Face3` in the viewport camera menu. Or reference `gs.usdc` under an
existing Z-up, meter-based stage. Copy this entire folder to another machine;
there are no absolute asset references or dependencies on the training workspace.

`gs.usdc` contains native `ParticleField3DGaussianSplat` geometry with degree-3
SH when present in the source. It is not a mesh or a USD Points approximation.
The receiving Isaac/Kit build must support particle-field rendering and register
this schema (OpenUSD 26.03+, or NVIDIA's backport extension
`omni.usd.schema.usd_particle_field`). Verify the receiving version before use.
This package was structurally checked with the versions in `manifest.json`;
Isaac RTX rendering is not verified by the CPU export check.

`cameras.usda` and `camera_poses.json` preserve the capture viewpoints. Cameras
look along -Z, with +Y up. World coordinates remain right-handed, Z-up, meters,
with no translation, scale, or rotation applied to the GS. Quaternion source
order is wxyz; USD quaternions retain the same orientation. The manifest records
the exact source hash and model identity. Source photographs are not included.

This is a visual-only asset. It contains no collision surfaces, rigid bodies,
physics scene, navigation map, robot, lights, or replacement of existing assets.
Collision implementation is pending the user's explicit GO. GS is not a solid
surface; visual/depth/LiDAR fidelity and physical contacts require separate checks.

To inspect the package on the development machine:

```bash
./export_isaac.sh --validate-bundle /absolute/path/to/this/folder
```

The trained radiance includes the captured lighting. Camera poses can be used
for an Isaac-versus-web screenshot comparison after Step 8 finishes. The native
RTX renderer can differ in color, antialiasing, and transparency from gsplat/Spark.

References: [NVIDIA particle fields](https://docs.omniverse.nvidia.com/materials-and-rendering/latest/particle-fields.html),
[GSplat converter](https://docs.omniverse.nvidia.com/extensions/latest/ext_gsplat-converter/manual.html).
