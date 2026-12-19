# 2026-12-17 仓库重组新旧路径对照表

自 `docs/FUSION_LOG.md` 移出归档，内容逐行保留。

- **新旧路径对照**（此前各条记录保留当时的路径）：

    | 旧路径 | 新路径 |
    |---|---|
    | `fusion/accumulation.py` | `fusion/lidar/accumulation.py` |
    | `fusion/background.py` | fusion/lidar/background.py, fusion/voxel_grid.py |
    | `fusion/compute.py` | `fusion/compute/dispatch.py` |
    | `fusion/compute_warp.py` | `fusion/compute/warp_kernels.py` |
    | `fusion/lidar_merge.py` | `fusion/lidar/merge.py` |
    | `fusion/motion.py` | fusion/lidar/motion.py, fusion/compute/numpy_kernels.py |
    | `fusion/preprocessing.py` | `fusion/lidar/preprocessing.py` |
    | `fusion/rgb_colour.py` | fusion/rgb/colouring.py, fusion/rgb/frames.py |
    | `fusion/thermal_map.py` | fusion/thermal/mapping.py, fusion/thermal/frames.py, fusion/thermal/hotspots.py |
    | `gateway/app.py` | `backend/app.py` |
    | `gateway/fusion_worker.py` | `backend/fusion_worker.py` |
    | `gateway/hub.py` | `backend/api/hub.py` |
    | `gateway/profile_history.py` | `backend/profile_history.py` |
    | `gateway/server.py` | `backend/api/server.py` |
    | `gateway/sim_launcher.py` | `backend/sim_launcher.py` |
    | `gateway/sources.py` | backend/sources/live.py, backend/sources/replay.py |
    | `gateway/state.py` | `backend/state.py` |
    | `portal_core/camera.py` | portal_core/calibration/pinhole.py, portal_core/calibration/presentation.py, portal_core/sensors/rgb.py, portal_core/sensors/instruments.py |
    | `portal_core/config.py` | portal_core/config/loader.py, portal_core/config/model.py, portal_core/config/conversion.py, portal_core/config/validation.py, portal_core/config/resources.py, portal_core/config/errors.py, portal_core/calibration/scene_baseline.py |
    | `portal_core/config_schema.py` | portal_core/config/schema/ (one module per config/*.yaml, field_types.py) |
    | `portal_core/image_stream.py` | `portal_core/sensors/image_stream.py` |
    | `portal_core/lidar.py` | `portal_core/sensors/lidar.py` |
    | `portal_core/live.py` | `portal_core/live/channel.py` |
    | `portal_core/live_control.py` | `portal_core/live/control.py` |
    | `portal_core/live_metrics.py` | `portal_core/live/metrics.py` |
    | `portal_core/profile_analysis.py` | `portal_core/profiling/analysis.py` |
    | `portal_core/profile_live.py` | `portal_core/profiling/live_stats.py` |
    | `portal_core/profiling.py` | `portal_core/profiling/recorder.py` |
    | `portal_core/run_io.py` | `portal_core/runs/reader.py` |
    | `portal_core/thermal.py` | `portal_core/sensors/thermal.py` |
    | `portal_core/truth.py` | `portal_core/runs/truth.py` |
    | `portal_core/writer.py` | `portal_core/runs/writer.py` |
    | `sim/asset_signatures.py` | `sim/scene_builder/environment/signatures.py` |
    | `sim/capture_plan.py` | `sim/acquisition/plan.py` |
    | `sim/capture_session.py` | `sim/acquisition/session.py` |
    | `sim/cart_refinement.py` | `sim/scene_builder/cart/refinement.py` |
    | `sim/geometry.py` | `sim/scene_builder/authoring/geometry.py` |
    | `sim/gs_edit.py` | `sim/scene_builder/environment/gaussians.py` |
    | `sim/lidar_raycast.py` | `sim/acquisition/lidar/raycast.py` |
    | `sim/lidar_returns.py` | `sim/acquisition/lidar/returns.py` |
    | `sim/lidar_settings.py` | `sim/acquisition/lidar/rtx_attributes.py` |
    | `sim/live_options.py` | portal_core/simulator_cli.py (with the option handling of sim/capture.py) |
    | `sim/live_session.py` | sim/liveview/session.py, sim/liveview/frame_encoder.py |
    | `sim/presentation.py` | `sim/scene_builder/presentation_camera.py` |
    | `sim/render_latency.py` | `sim/acquisition/render_latency.py` |
    | `sim/rgb_capture.py` | `sim/acquisition/rgb.py` |
    | `sim/room_proxy.py` | `sim/scene_builder/environment/lidar_proxy.py` |
    | `sim/scene/__init__.py` | `sim/scene_builder/__init__.py` |
    | `sim/scene/build.py` | `sim/scene_builder/build.py` |
    | `sim/scene/cart.py` | `sim/scene_builder/cart/build.py` |
    | `sim/scene/cart_sources.py` | `sim/scene_builder/cart/frozen_asset.py` |
    | `sim/scene/checks.py` | `sim/scene_builder/checks.py` |
    | `sim/scene/context.py` | `sim/scene_builder/context.py` |
    | `sim/scene/export.py` | `sim/scene_builder/export.py` |
    | `sim/scene/placement.py` | `sim/scene_builder/portal/placement.py` |
    | `sim/scene/rig.py` | sim/scene_builder/track.py, sim/scene_builder/visibility.py, sim/scene_builder/environment/stage.py, sim/scene_builder/portal/frame.py |
    | `sim/scene/sensors.py` | `sim/scene_builder/portal/instruments.py` |
    | `sim/scene_preview.py` | `sim/scene_builder/preview.py` |
    | `sim/thermal_capture.py` | `sim/acquisition/thermal.py` |
    | `sim/usd_geom.py` | `sim/scene_builder/authoring/usd_prims.py` |
    | `sim/usd_paths.py` | `sim/scene_builder/authoring/prim_paths.py` |
    | `synth/thermal_batch.py` | `synth/thermal_fault_batch.py` |
    | `tests/reference_fusion_loops.py` | tests/: fixtures/reference_fusion_loops.py |
    | `tests/test_boundaries.py` | tests/: fixtures/source_tree.py, architecture/test_usd_path_convention.py, architecture/test_truth_isolation.py, architecture/test_isaac_isolation.py, architecture/test_backend_frontend_roles.py |
    | `tests/test_capture_layer.py` | tests/: fixtures/lidar_returns.py, unit/portal_core/config/test_validation.py, unit/portal_core/runs/test_truth.py, unit/portal_core/test_simulator_cli.py, unit/sim/acquisition/test_plan.py, unit/sim/acquisition/test_lidar_returns.py, unit/evaluation/test_m1_lidar.py, regression/test_capture_equivalence.py |
    | `tests/test_colour_accuracy.py` | tests/: unit/portal_core/config/test_validation.py, unit/evaluation/test_colour_accuracy.py |
    | `tests/test_colour_quality.py` | tests/: unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring_quality.py, unit/tools/test_run_fusion.py |
    | `tests/test_config_layer.py` | tests/: architecture/test_config_access.py, unit/portal_core/config/test_loader.py, unit/portal_core/sensors/test_lidar.py, unit/portal_core/live/test_channel.py, unit/sim/scene_builder/test_signatures.py, integration/test_recording_to_fusion.py |
    | `tests/test_evaluation_config.py` | tests/: unit/portal_core/config/test_validation.py, unit/evaluation/test_m1_lidar.py |
    | `tests/test_free_camera.py` | tests/: fixtures/free_camera.py, unit/portal_core/calibration/test_presentation.py, unit/portal_core/live/test_control.py, unit/backend/sources/test_replay.py, unit/backend/test_app.py, unit/backend/test_client_config.py |
    | `tests/test_fusion_components.py` | tests/: unit/fusion/lidar/test_preprocessing.py, unit/fusion/lidar/test_motion.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/test_online.py, unit/tools/test_pointcloud_view.py |
    | `tests/test_fusion_compute.py` | tests/: fixtures/registration_inputs.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/compute/test_dispatch.py, unit/fusion/compute/test_numpy_kernels.py, unit/fusion/compute/test_warp_kernels.py |
    | `tests/test_fusion_review_round1.py` | tests/: unit/fusion/rgb/test_colouring_deferral.py, unit/fusion/compute/test_dispatch.py, unit/fusion/compute/test_numpy_kernels.py, unit/backend/test_fusion_worker.py, regression/test_fusion_vectorised_equivalence.py |
    | `tests/test_fusion_vectorised.py` | tests/: fixtures/reference_fusion_loops.py, unit/fusion/lidar/test_motion.py, unit/fusion/compute/test_numpy_kernels.py, regression/test_fusion_vectorised_equivalence.py |
    | `tests/test_fusion_view.py` | tests/: unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/calibration/test_presentation.py, unit/fusion/lidar/test_preprocessing.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/test_online.py, unit/backend/api/test_hub.py, unit/backend/test_state.py, unit/backend/test_client_config.py, unit/backend/test_fusion_worker.py, unit/frontend/logic/test_projection.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_icp_benchmark.py` | tests/: unit/portal_core/config/test_loader.py, unit/evaluation/test_icp_benchmark.py |
    | `tests/test_live_viewer.py` | tests/: fixtures/live_session.py, unit/portal_core/config/test_validation.py, unit/portal_core/live/test_channel.py, unit/portal_core/live/test_control.py, unit/portal_core/live/test_metrics.py, unit/backend/api/test_server.py, unit/backend/sources/test_replay.py, unit/backend/test_app.py, unit/backend/test_state.py, unit/backend/test_fusion_worker.py, unit/sim/acquisition/test_plan.py, unit/frontend/logic/test_acquisition.py, integration/test_live_to_browser.py |
    | `tests/test_m1_lidar.py` | tests/: fixtures/lidar_recording.py, unit/portal_core/sensors/test_lidar.py, unit/portal_core/runs/test_reader_writer.py, unit/portal_core/live/test_channel.py, unit/fusion/test_online.py |
    | `tests/test_m2_rgb.py` | tests/: fixtures/rgb_recording.py, unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/sensors/test_rgb.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/backend/sources/test_replay.py, unit/sim/scene_builder/test_placement.py, integration/test_live_to_browser.py, integration/test_camera_placement_to_browser.py |
    | `tests/test_m3_eval.py` | tests/: unit/synth/test_thermal_fault_batch.py, unit/evaluation/test_thermal_accuracy.py |
    | `tests/test_m3_hotspot_rules.py` | tests/: unit/portal_core/sensors/test_thermal.py, unit/fusion/thermal/test_hotspots.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_m3_integration.py` | tests/: fixtures/thermal_stream.py, unit/portal_core/sensors/test_thermal.py, unit/backend/sources/test_replay.py, unit/backend/test_fusion_worker.py, unit/tools/test_run_fusion.py |
    | `tests/test_m3_review_fixes.py` | tests/: fixtures/thermal_stream.py, unit/portal_core/sensors/test_thermal.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/fusion/thermal/test_mapping.py, unit/backend/test_state.py |
    | `tests/test_m3_thermal_contract.py` | tests/: architecture/test_truth_isolation.py, unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/sensors/test_thermal.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/synth/test_thermal_parts.py |
    | `tests/test_m3_thermal_synth.py` | tests/: unit/synth/test_thermal.py |
    | `tests/test_m3_thermal_viewer.py` | tests/: fixtures/thermal_stream.py, unit/backend/api/test_hub.py, unit/backend/test_client_config.py, unit/frontend/logic/test_projection.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_m4_alerts.py` | tests/: unit/fusion/test_decision.py, unit/fusion/test_online.py, unit/evaluation/test_alert_accuracy.py |
    | `tests/test_motion_robustness.py` | tests/: unit/evaluation/test_motion_robustness.py |
    | `tests/test_profile_panel.py` | tests/: unit/portal_core/config/test_validation.py, unit/portal_core/profiling/test_analysis.py, unit/portal_core/profiling/test_live_stats.py, unit/portal_core/test_simulator_cli.py, unit/backend/test_app_profiling.py, unit/backend/test_sim_launcher.py, unit/backend/test_profile_history.py, unit/frontend/logic/test_perf_logic.py, unit/frontend/test_page_wiring.py |
    | `tests/test_profiling.py` | tests/: fixtures/profile_sessions.py, unit/portal_core/config/test_loader.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/profiling/test_recorder.py, unit/portal_core/profiling/test_analysis.py, unit/portal_core/test_simulator_cli.py, unit/backend/test_app_profiling.py, unit/sim/acquisition/test_plan.py |
    | `tests/test_render_latency.py` | tests/: unit/portal_core/test_simulator_cli.py, unit/sim/acquisition/test_plan.py, unit/sim/acquisition/test_render_latency.py, unit/evaluation/test_render_latency.py |
    | `tests/test_replay_seek.py` | tests/: unit/portal_core/live/test_control.py, unit/backend/sources/test_live.py, unit/backend/sources/test_replay.py |
    | `tests/test_rgb_colour.py` | tests/: fixtures/rgb_colouring.py, architecture/test_backend_frontend_roles.py, unit/portal_core/calibration/test_pinhole.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring.py, unit/fusion/rgb/test_colouring_deferral.py, unit/fusion/test_projection.py, unit/fusion/test_online.py, unit/backend/test_fusion_worker.py, unit/tools/test_run_fusion.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_rgb_colour_speed.py` | tests/: unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring_deferral.py |
    | `tests/test_scene_layer.py` | tests/: fixtures/usd.py, architecture/test_tracked_files.py, unit/portal_core/config/test_validation.py, unit/sim/scene_builder/test_geometry.py, unit/sim/scene_builder/test_prim_paths.py, unit/sim/scene_builder/test_placement.py, unit/sim/scene_builder/test_frozen_asset.py, unit/sim/scene_builder/test_visibility.py, unit/sim/scene_builder/test_context.py |
    | `tests/test_sim_launcher.py` | tests/: unit/portal_core/test_simulator_cli.py, unit/backend/test_sim_launcher.py |
    | `tests/test_source_switch.py` | tests/: unit/backend/test_app.py |
    | `tests/test_thermal_fusion.py` | tests/: fixtures/thermal_mapping.py, unit/fusion/thermal/test_mapping.py, unit/fusion/thermal/test_hotspots.py, unit/fusion/test_online.py, regression/test_projection_equivalence.py |
    | `viewer/acquisition.js` | `frontend/logic/acquisition.js` |
    | `viewer/app.js` | frontend/app.js, frontend/shell/state.js, frontend/shell/navigation.js, frontend/shell/sim_launch.js, frontend/pages/fusion_page.js, frontend/pages/sensors_page.js, frontend/pages/perf_page.js, frontend/render/stage3d.js |
    | `viewer/fusion_logic.js` | `frontend/logic/fusion_logic.js` |
    | `viewer/index.html` | `frontend/index.html` |
    | `viewer/perf_logic.js` | `frontend/logic/perf_logic.js` |
    | `viewer/pointcloud.js` | `frontend/render/pointcloud_view.js` |
    | `viewer/projection.js` | `frontend/logic/projection.js` |
    | `viewer/style.css` | `frontend/style.css` |
    | `gateway/__main__.py (kept as the alias entry)` | backend/__main__.py, backend/client_config.py |
    | `gateway/__init__.py (kept)` | `backend/__init__.py` |
