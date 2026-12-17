"""Side RGB cameras from configuration to the browser: placement, calibration, backend configuration, frontend layers."""
from __future__ import annotations

import json
import unittest

import numpy as np

from portal_core.calibration.pinhole import instrument_camera_calibration, project_point
from portal_core.config import load_config
from portal_core.sensors.instruments import sensor_parameters
from tests.fixtures.node import run_node


class SideCameras(unittest.TestCase):
    """Side RGB cameras: placement, coverage of the passing cart, and the camera list sent to the browser."""

    def test_side_mounts_coverage_and_browser_bases(self):
        from sim.scene_builder.portal.placement import place_all
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg
        from backend.client_config import build_client_config
        cfg = load_config(environ={})
        data = cfg.as_dict()
        placements = place_all(data['portal'], data['sensors'])
        self.assertEqual(len(placements), 9)
        boxes = {}
        for p in placements:
            R = rotmat_rpy_deg(*p.rpy_deg)
            extent = np.abs(R) @ (p.size_xyz / 2)
            boxes[p.id] = (p.center - extent, p.center + extent)
        client = build_client_config(cfg, source_kind='live', bg_pass=None, replay_pass=None)
        rgb_ids = [i['id'] for i in client['instruments'] if i['type'] == 'rgb']
        self.assertEqual(rgb_ids, ['rgb_top', 'rgb_left', 'rgb_right'])
        for p in (p for p in placements if p.type == 'rgb' and p.side):
            for name, box in boxes.items():
                if name != p.id:
                    self.assertTrue(np.any(boxes[p.id][0] > box[1]) or np.any(box[0] > boxes[p.id][1]),
                                    (p.id, name))
            inst = next(i for i in data['sensors']['instances'] if i['id'] == p.id)
            params = sensor_parameters(data['sensors'], inst)
            T = np.eye(4)
            T[:3, :3] = rotmat_rpy_deg(*p.rpy_deg)
            T[:3, 3] = p.origin
            for profile in ('live', 'dataset'):
                prm = dict(params, **params['profiles'][profile])
                cam = instrument_camera_calibration(prm, data['sensors']['camera_defaults'], T, p.frame_id)
                # 4 mm lens scans the passing cart: in the frame where it passes the camera, the side frame from rail
                # top to cart top and one whole wheel (flange circle) are visible; the pass covers the whole side.
                sign = 1 if p.side == 'left' else -1
                wheel = data['cart_model']['wheel']
                frame_y = data['portal']['cart']['width_y'] / 2 * sign
                wheel_y = (wheel['center_y'] + wheel['width'] / 2) * sign
                x0 = p.origin[0]
                points = [[x0, frame_y, 0.0], [x0, frame_y, data['portal']['cart']['height']]]
                points += [[x0 + dx, wheel_y, wheel['tread_radius'] + dz] for dx, dz in
                           ((-wheel['flange_radius'], 0), (wheel['flange_radius'], 0), (0, -wheel['flange_radius']),
                            (0, wheel['flange_radius']))]
                for point in points:
                    u, v, depth = project_point(point, cam)
                    self.assertGreater(depth, 0)
                    self.assertTrue(0 <= u <= prm['resolution'][0], (p.id, point, u))
                    self.assertTrue(0 <= v <= prm['resolution'][1], (p.id, point, v))
                script = ("const L=require('./frontend/logic/fusion_logic.js');const a=JSON.parse(process.argv[1]);"
                          "const layers=L.createLayerState();L.syncRgbLayers(layers,a.rgbIds,0.85);"
                          "console.log(JSON.stringify({mode:L.resolveViewMode({currentMode:a.camId,source:'live',userChoseMode:true}).mode,"
                          "hasLayer:Boolean(layers.rgb_cameras[a.camId])}));")
                parsed = run_node(script, json.dumps(dict(camId=p.id, rgbIds=rgb_ids)))
                self.assertEqual(parsed['mode'], 'sim')
                self.assertTrue(parsed['hasLayer'])
