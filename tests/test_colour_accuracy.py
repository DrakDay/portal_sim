"""Synthetic deterministic evaluation contracts; no simulator or rendering."""
import ast
import json
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest

import numpy as np

from evaluation.colour_accuracy import (closest_on_triangles, linear_to_srgb, nearest_surface,
                                       reference_colours, score, truth_alignment, evaluate)
from portal_core.config import ConfigError, load_config


class ColourAccuracyTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(environ={}).evaluation.colour_accuracy

    def test_known_colours_and_gross_threshold(self):
        rgb = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 0]])
        expected = np.array([[255, 0, 0]] * 3)
        result = score(rgb, expected, [True, True, False], [True]*3, self.config)
        self.assertAlmostEqual(result['rgb_rmse'], 255 / np.sqrt(3))
        self.assertEqual(result['rgb_gross_fraction'], 0.5)
        self.assertAlmostEqual(result['chroma_angle_mean_deg'], 45)
        self.assertAlmostEqual(result['coverage'], 2/3)
        self.assertEqual(score(rgb, expected, [True]*3, [True]*3,
                               replace(self.config, gross_rgb_rmse=255))['rgb_gross_fraction'], 0)

    def test_scalar_exposure_and_black(self):
        expected = linear_to_srgb(np.array([[0.5, 0.1, 0.05], [0, 0, 0]])) * 255
        rgb = linear_to_srgb(np.array([[0.25, 0.05, 0.025], [0, 0, 0]])) * 255
        result = score(rgb, expected, [True]*2, [True]*2, self.config)
        self.assertGreater(result['rgb_rmse'], 0)
        self.assertAlmostEqual(result['chroma_angle_mean_deg'], 0, places=5)
        self.assertEqual(result['chroma_dark_excluded'], 1)

    def test_unmatched_uncoloured_and_empty(self):
        rgb = np.array([[255, 0, 0], [0, 255, 0]])
        result = score(rgb, rgb, [True, False], [False, True], self.config)
        self.assertEqual(result['scored'], 0)
        self.assertEqual(result['matched_coverage'], 0)
        self.assertIsNone(result['rgb_rmse'])
        self.assertIsNone(score(np.empty((0,3)), np.empty((0,3)), [], [], self.config)['coverage'])

    def test_exact_nearest_surface_and_batch_invariance(self):
        tri = np.array([[[0,0,0], [1,0,0], [0,1,0]], [[0,0,2], [1,0,2], [0,1,2]]], float)
        points = np.array([[0.2,0.2,0.3], [2,0,0], [0.2,0.2,1.9]])
        d, ids, bary = nearest_surface(points, tri, 1)
        np.testing.assert_allclose(d, [0.3, 1, 0.1])
        np.testing.assert_array_equal(ids, [0,0,1])
        np.testing.assert_allclose(bary[0], [0.6,0.2,0.2])
        for a, b in zip((d,ids,bary), nearest_surface(points, tri, 8)):
            np.testing.assert_array_equal(a,b)
        # Compare acceleration to exhaustive triangle distances, including edge regions.
        rng = np.random.default_rng(42)
        tri = rng.normal(size=(30,3,3))
        points = rng.normal(size=(20,3))
        d, ids, _ = nearest_surface(points, tri, 7)
        for i,p in enumerate(points):
            exhaustive,_ = closest_on_triangles(p, tri)
            self.assertEqual(ids[i], np.argmin(exhaustive))
            self.assertAlmostEqual(d[i]**2, exhaustive.min())

    def test_texture_and_constant_linear_colours(self):
        ref = dict(materials=np.array([0,1]), linear_colours=np.array([[0,0,0],[0.5,0.5,0.5]]),
                   uv=np.array([[[0.5,0.5]]*3]*2), texture_0=np.array([[[255,0,0]]],np.uint8))
        colours = reference_colours(ref,np.array([0,1]),np.array([[1,0,0]]*2))
        np.testing.assert_allclose(colours[0],[255,0,0])
        np.testing.assert_allclose(colours[1],linear_to_srgb(np.array([0.5]*3))*255)

    def test_truth_anchor_interpolates_without_fitting(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'trajectory.csv'
            path.write_text('t,cart_x\n0,-1\n1,0\n',encoding='utf-8')
            scans = [dict(new_accumulated=2,track_t=0.5,track_displacement=0.1)]
            self.assertAlmostEqual(truth_alignment(path,scans)['x_offset_m'],-0.6)
            scans[0]['track_t'] = 2
            with self.assertRaises(ValueError):
                truth_alignment(path,scans)

    def test_typed_threshold_validation(self):
        for setting in ({'surface_max_distance_m':0}, {'gross_rgb_rmse':256},
                        {'gross_chroma_angle_deg':91}, {'query_batch_size':0}, {'typo':1}):
            with self.assertRaises(ConfigError):
                load_config(environ={}, overrides={'evaluation': {'colour_accuracy':setting}})

    def test_saved_file_evaluation_and_asset_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run, fusion = root/'pass_test', root/'fusion'
            (run/'truth').mkdir(parents=True)
            fusion.mkdir()
            manifest = dict(pass_id='pass_test', plan={'defects':[]}, scene={'cart_asset_sha16':'a'*16},
                            streams={'camera_test':{'kind':'rgb'}})
            (run/'manifest.json').write_text(json.dumps(manifest),encoding='utf-8')
            (run/'truth/cart_trajectory.csv').write_text('t,cart_x\n0,-1\n1,-1\n',encoding='utf-8')
            results = dict(summary=dict(pass_id='pass_test',rgb_colour={'source':'png'},background=None),
                           scans=[dict(new_accumulated=2,track_t=0.5,track_displacement=0,
                                       colour={'per_camera':{'camera_test':2}})], resolved_config={})
            (fusion/'results.json').write_text(json.dumps(results),encoding='utf-8')
            np.savez(fusion/'cart_cloud_rgb.npz',rows=[[-0.8,0.2,0,0],[-0.7,0.2,0,0]],
                     rgb=[[255,0,0],[0,0,0]],count=[2,0],coloured=[True,False])
            reference = root/'reference.npz'
            np.savez(reference,triangles=[[[0,0,0],[1,0,0],[0,1,0]]],uv=[[[0,0]]*3],
                     parts=['frame'],materials=[0],linear_colours=[[1.,0,0]],
                     metadata=json.dumps({'asset_sha256':'a'*64}))
            cfg = load_config(environ={})
            report = evaluate(run,fusion,reference,cfg)
            self.assertAlmostEqual(report['total']['rgb_rmse'],0)
            self.assertEqual(report['parts']['frame']['coverage'],0.5)
            self.assertEqual(report['per_camera']['camera_test']['selected_observations'],2)
            self.assertEqual(report,evaluate(run,fusion,reference,cfg))
            manifest['scene']['cart_asset_sha16'] = 'b'*16
            (run/'manifest.json').write_text(json.dumps(manifest),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'hash differs'):
                evaluate(run,fusion,reference,cfg)

    def test_fusion_never_imports_evaluation_or_truth(self):
        root = Path(__file__).resolve().parents[1]
        for path in (root/'fusion').glob('*.py'):
            tree = ast.parse(path.read_text(encoding='utf-8'))
            imports = [a.name for n in ast.walk(tree) if isinstance(n,ast.Import) for a in n.names]
            imports += [n.module or '' for n in ast.walk(tree) if isinstance(n,ast.ImportFrom)]
            self.assertFalse(any(m.startswith(('evaluation','portal_core.runs.truth')) for m in imports),path)


if __name__ == '__main__':
    unittest.main()
