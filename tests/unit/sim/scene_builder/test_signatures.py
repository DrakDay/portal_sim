"""sim/scene_builder/environment/signatures.py: signatures of the derived lab assets.

The recorded sidecars hold repository-relative POSIX paths since 2026-12-17, so these checks no longer have to
reproduce the separators of the machine that wrote them.
"""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core.config import load_config
from sim.scene_builder.environment.signatures import (gaussian_signatures, gaussian_source, room_proxy_signature,
                                                      room_proxy_source)
from tests.fixtures.repository import ROOT


class SidecarTests(unittest.TestCase):
    def test_resolved_defaults_preserve_existing_asset_signatures(self):
        lab = load_config(environ={}).as_dict()['lab_room']

        def recorded(group: str) -> dict:
            path = ROOT / lab[group]['output']
            return json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))

        cart = recorded('cart_display')
        source = (Path(lab['source']['dir']) / lab['source']['gaussians']).as_posix()
        origin = np.asarray(lab['registration']['origin_in_room'])
        origin[0] += lab['registration']['cart_x_in_portal_frame']
        gaussian = gaussian_signatures(lab, source, cart['source_sha256'], origin.round(6).tolist())
        for kind, group in dict(hollow='hollow_cart', cart_only='cart_display', cleaned='background_cleanup').items():
            with self.subTest(kind=kind):
                sidecar = recorded(group)
                self.assertEqual(gaussian[kind], {key: sidecar[key] for key in gaussian[kind]})
        proxy = recorded('lidar_room_proxy')
        signature, tag = room_proxy_signature(lab, room_proxy_source(ROOT, lab), proxy['signature']['source_size'],
                                              proxy['signature']['source_mtime'])
        self.assertEqual(signature, proxy['signature'])
        self.assertEqual(tag, proxy['tag'])

    def test_signatures_do_not_depend_on_asset_roots(self):
        """P1 fix: shared read-only asset roots outside the checkout must still match the recorded sidecars."""
        tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        environ = {'PORTAL_SIM_LAB_ASSETS_ROOT': str(tmp / 'lab'), 'PORTAL_SIM_SOURCE_SCAN_ROOT': str(tmp / 'source')}
        cfg = load_config(environ=environ)
        self.assertTrue(Path(cfg.as_dict()['lab_room']['source']['dir']).is_absolute())   # IO paths follow the roots
        lab = cfg.as_dict(resolve_paths=False)['lab_room']
        recorded = {group: json.loads((ROOT / 'assets/lab' / Path(lab[group]['output']).name).with_suffix('.json')
                                      .read_text(encoding='utf-8'))
                    for group in ('hollow_cart', 'cart_display', 'background_cleanup', 'lidar_room_proxy')}
        origin = np.asarray(lab['registration']['origin_in_room'])
        origin[0] += lab['registration']['cart_x_in_portal_frame']
        gaussian = gaussian_signatures(lab, gaussian_source(ROOT, lab), recorded['cart_display']['source_sha256'],
                                       origin.round(6).tolist())
        for kind, group in dict(hollow='hollow_cart', cart_only='cart_display', cleaned='background_cleanup').items():
            with self.subTest(kind=kind):
                self.assertEqual(gaussian[kind], {key: recorded[group][key] for key in gaussian[kind]})
        proxy = recorded['lidar_room_proxy']
        _, tag = room_proxy_signature(lab, room_proxy_source(ROOT, lab), proxy['signature']['source_size'],
                                      proxy['signature']['source_mtime'])
        self.assertEqual(tag, proxy['tag'])
