"""fusion/voxel_grid.py: packed keys, the shared union-find and the shared neighbourhood.

The union-find and the offsets became shared on 2026-12-20 (Commit 3.1): until then the hotspot
clustering and the scan segmentation each carried their own copy, with different union rules. These
tests pin the primitives, and then check that both clusterings built on them still agree with a brute
-force reference about what is connected to what -- which is the only property either caller relies on.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.lidar.segmentation import cluster
from fusion.thermal.hotspots import cluster_voxel_keys
from fusion.voxel_grid import (KEY_OFFSET, KEY_STRIDE, UnionFind, key_indices, neighbour_offsets,
                               occupancy_grid, voxel_keys, yz_in_packed_range)


def brute_force_components(ijk: np.ndarray, gap: int = 1) -> list[set[int]]:
    """Connected components of integer voxel coordinates by Chebyshev distance <= gap, the slow way.

    An O(n^2) adjacency matrix and a breadth-first flood fill: no packing, no union-find, no sorting,
    no half-neighbourhood trick. It is the independent answer the two production clusterings are
    checked against, so it shares none of their machinery.
    """
    n = len(ijk)
    adjacent = [[j for j in range(n) if j != i and int(np.abs(ijk[i] - ijk[j]).max()) <= gap] for i in range(n)]
    seen = [False] * n
    out = []
    for start in range(n):
        if seen[start]:
            continue
        seen[start] = True
        group, queue = {start}, [start]
        while queue:
            node = queue.pop()
            for j in adjacent[node]:
                if not seen[j]:
                    seen[j] = True
                    group.add(j)
                    queue.append(j)
        out.append(group)
    return sorted(out, key=lambda g: min(g))


class PackedKeys(unittest.TestCase):
    def test_keys_round_trip_through_their_indices(self):
        rng = np.random.default_rng(1)
        xyz = rng.uniform(-3.0, 3.0, (500, 3))
        keys = voxel_keys(xyz, 0.01)
        back = key_indices(keys) - KEY_OFFSET
        np.testing.assert_array_equal(back, np.floor(xyz / 0.01).astype(np.int64))

    def test_yz_range_check_follows_the_packed_field_width(self):
        inside = np.array([[0.0, 1.0, 2.0], [0.0, -1.0, 0.5]])
        self.assertTrue(yz_in_packed_range(inside, 0.01))
        self.assertTrue(yz_in_packed_range(np.zeros((0, 3)), 0.01))     # nothing to overflow
        far = np.array([[0.0, (KEY_STRIDE - KEY_OFFSET) * 0.01 + 1.0, 0.0]])
        self.assertFalse(yz_in_packed_range(far, 0.01))

    def test_occupancy_grid_is_exact_membership_over_the_bounding_box(self):
        rng = np.random.default_rng(2)
        xyz = rng.uniform([-0.4, -0.3, 0.0], [0.4, 0.3, 0.3], (300, 3))
        keys = np.unique(voxel_keys(xyz, 0.01))
        grid, lo = occupancy_grid(keys, pad=1)
        self.assertIsNotNone(grid)
        idx = key_indices(keys) - lo
        self.assertTrue(grid[idx[:, 0], idx[:, 1], idx[:, 2]].all())
        self.assertEqual(int(grid.sum()), len(keys), 'no cell may be occupied that no key names')


class SharedUnionFind(unittest.TestCase):
    def test_merging_builds_the_expected_equivalence_classes(self):
        uf = UnionFind(7)
        uf.union(0, 1)
        uf.union(1, 2)
        uf.union(4, 5)
        roots = uf.roots()
        self.assertEqual(roots[0], roots[1])
        self.assertEqual(roots[0], roots[2])
        self.assertEqual(roots[4], roots[5])
        self.assertNotEqual(roots[0], roots[4])
        self.assertNotEqual(roots[3], roots[0])                          # untouched items stay alone
        self.assertNotEqual(roots[6], roots[4])

    def test_union_pairs_merges_every_pair_including_numpy_input(self):
        uf = UnionFind(6)
        uf.union_pairs(np.array([0, 2, 4]), np.array([1, 3, 5]))
        roots = uf.roots()
        self.assertEqual({int(roots[0])}, {int(roots[1])})
        self.assertEqual(len(set(roots.tolist())), 3)

    def test_union_is_idempotent_and_order_independent(self):
        a, b = UnionFind(5), UnionFind(5)
        for _ in range(3):
            a.union(0, 1)
            a.union(1, 2)
        b.union(2, 1)
        b.union(1, 0)
        self.assertEqual(len({int(r) for r in a.roots()[:3]}), 1)
        self.assertEqual(len({int(r) for r in b.roots()[:3]}), 1)

    def test_roots_resolves_every_item_to_a_representative(self):
        uf = UnionFind(200)
        for i in range(199):                                             # one long chain, the worst case for find()
            uf.union(i, i + 1)
        self.assertEqual(len(set(uf.roots().tolist())), 1)

    def test_empty_union_find_has_no_roots(self):
        self.assertEqual(UnionFind(0).roots().tolist(), [])


class NeighbourOffsets(unittest.TestCase):
    def test_gap_one_is_half_the_26_neighbourhood(self):
        offs = neighbour_offsets(1)
        self.assertEqual(len(offs), 13)
        self.assertTrue(all(max(abs(d) for d in o) == 1 for o in offs))
        self.assertNotIn((0, 0, 0), offs)

    def test_each_offset_and_its_negation_appear_exactly_once_between_them(self):
        """Half the neighbourhood: for every displacement, exactly one of (d, -d) is listed."""
        for gap in (1, 2, 3):
            offs = set(neighbour_offsets(gap))
            full = {(dx, dy, dz)
                    for dx in range(-gap, gap + 1) for dy in range(-gap, gap + 1) for dz in range(-gap, gap + 1)
                    if (dx, dy, dz) != (0, 0, 0)}
            self.assertEqual(len(offs) * 2, len(full), gap)
            for d in full:
                neg = (-d[0], -d[1], -d[2])
                self.assertEqual((d in offs) + (neg in offs), 1, f'gap {gap}, offset {d}')

    def test_gap_below_one_is_refused(self):
        for bad in (0, -1):
            with self.assertRaises(ValueError) as ctx:
                neighbour_offsets(bad)
            self.assertIn('gap must be >= 1', str(ctx.exception))


class ClusteringsAgreeWithBruteForce(unittest.TestCase):
    """Both clusterings, on the same voxels, against an independent O(n^2) neighbour sweep."""

    VOXEL = 0.05

    def _voxel_points(self, rng, n):
        """Points in distinct voxels of a VOXEL grid: a few blobs plus scattered singles.

        Returns (ijk, xyz, keys), the three forms the two clusterings and the reference each want. The
        keys come from `voxel_keys` rather than being packed by hand, because that is what production
        passes in: it adds KEY_OFFSET, without which a negative voxel index does not round-trip through
        the packed fields and the clustering is being asked about keys it never sees (2026-12-20).
        """
        ijk = set()
        while len(ijk) < n:
            c = rng.integers(-15, 15, 3)
            for _ in range(int(rng.integers(1, 12))):
                ijk.add(tuple(int(v) for v in c + rng.integers(-1, 2, 3)))
                if len(ijk) >= n:
                    break
        rows = np.array(sorted(ijk), np.int64)[:n]
        xyz = (rows + 0.5) * self.VOXEL                                  # one point at each voxel centre
        keys = voxel_keys(xyz, self.VOXEL)
        np.testing.assert_array_equal(key_indices(keys) - KEY_OFFSET, rows)    # the fixture must be coherent
        return rows, xyz, keys

    def test_hotspot_clustering_finds_the_brute_force_components(self):
        rng = np.random.default_rng(5)
        for trial in range(12):
            ijk, _, keys = self._voxel_points(rng, int(rng.integers(5, 40)))
            got = sorted((set(c.tolist()) for c in cluster_voxel_keys(keys, gap=1)), key=lambda g: min(g))
            self.assertEqual(got, brute_force_components(ijk, 1), f'trial {trial}')

    def test_scan_clustering_finds_the_brute_force_components(self):
        rng = np.random.default_rng(6)
        for trial in range(12):
            ijk, xyz, _ = self._voxel_points(rng, int(rng.integers(5, 40)))
            got = sorted((set(c.tolist()) for c in cluster(xyz, voxel_m=self.VOXEL, min_points=1)),
                         key=lambda g: min(g))
            self.assertEqual(got, brute_force_components(ijk, 1), f'trial {trial}')

    def test_both_clusterings_agree_with_each_other_on_the_same_voxels(self):
        rng = np.random.default_rng(7)
        for trial in range(20):
            _, xyz, keys = self._voxel_points(rng, int(rng.integers(10, 120)))
            hot = sorted(sorted(c.tolist()) for c in cluster_voxel_keys(keys, gap=1))
            scan = sorted(sorted(c.tolist()) for c in cluster(xyz, voxel_m=self.VOXEL, min_points=1))
            self.assertEqual(hot, scan, f'trial {trial}')

    def test_hotspot_clustering_wants_keys_from_voxel_keys_not_hand_packed_ones(self):
        """The input contract: packed keys carry KEY_OFFSET, and a key without it may split a cluster.

        Written after a draft of the test above packed its own keys and read a false failure as a bug in
        the clustering (2026-12-20). The three voxels here are mutually adjacent. Fed through
        `voxel_keys` they come back as one group; packed by hand, the one with a negative Z index sits
        in a different packed field altogether and comes back alone. `cluster_voxel_keys` cannot detect
        the difference -- 0 and -1 are both valid 16-bit field contents -- so it is recorded here
        instead, where anyone reaching for the function will meet it.
        """
        rows = np.array([[8, 1, -1], [9, 1, -1], [9, 1, 0]], np.int64)
        self.assertEqual(int(np.abs(rows[1] - rows[2]).max()), 1, 'the fixture voxels must be adjacent')
        proper = voxel_keys((rows + 0.5) * self.VOXEL, self.VOXEL)
        self.assertEqual([sorted(c.tolist()) for c in cluster_voxel_keys(proper, gap=1)], [[0, 1, 2]])
        hand_packed = (rows[:, 0] * KEY_STRIDE + rows[:, 1]) * KEY_STRIDE + rows[:, 2]
        self.assertEqual([sorted(c.tolist()) for c in cluster_voxel_keys(hand_packed, gap=1)], [[0, 1], [2]])


class ScanClusterOrdering(unittest.TestCase):
    def test_equal_sized_clusters_are_ordered_by_their_first_member(self):
        """Two clusters of the same size must come back in a fixed order, not union-find's root order.

        Before the shared union-find the order of equal-size clusters followed whichever voxel became a
        root, an accident of the union rule. CartIdentifier.choose takes max(), which returns the FIRST
        maximum, so that accident could decide which cluster was called the cart.
        """
        voxel = 0.05
        far = np.array([[0.0, 0.0, 0.0], [0.0, voxel, 0.0], [0.0, 2 * voxel, 0.0],
                        [5.0, 0.0, 0.0], [5.0, voxel, 0.0], [5.0, 2 * voxel, 0.0]])
        out = cluster(far, voxel_m=voxel, min_points=1)
        self.assertEqual([len(c) for c in out], [3, 3])
        self.assertEqual(out[0].tolist(), [0, 1, 2])
        self.assertEqual(out[1].tolist(), [3, 4, 5])
        reversed_rows = far[::-1].copy()
        out_r = cluster(reversed_rows, voxel_m=voxel, min_points=1)
        self.assertEqual(out_r[0].tolist(), [0, 1, 2], 'the order must follow the rows given, every time')

    def test_larger_clusters_still_come_first(self):
        voxel = 0.05
        rows = np.vstack([np.array([[5.0, i * voxel, 0.0] for i in range(3)]),      # 3 points, listed first
                          np.array([[0.0, i * voxel, 0.0] for i in range(6)])])     # 6 points, listed second
        out = cluster(rows, voxel_m=voxel, min_points=1)
        self.assertEqual([len(c) for c in out], [6, 3])
        self.assertEqual(out[0].tolist(), [3, 4, 5, 6, 7, 8])

    def test_min_points_drops_the_small_ones(self):
        voxel = 0.05
        rows = np.vstack([np.array([[0.0, i * voxel, 0.0] for i in range(5)]), np.array([[9.0, 0.0, 0.0]])])
        self.assertEqual([len(c) for c in cluster(rows, voxel_m=voxel, min_points=2)], [5])
        self.assertEqual([len(c) for c in cluster(rows, voxel_m=voxel, min_points=1)], [5, 1])
        self.assertEqual(cluster(rows, voxel_m=voxel, min_points=6), [])
        self.assertEqual(cluster(np.zeros((0, 3)), voxel_m=voxel, min_points=1), [])
