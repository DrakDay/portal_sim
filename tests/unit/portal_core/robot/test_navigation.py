"""portal_core/robot/navigation.py: grid inflation, A* and route simplification. Pure, no Isaac."""
from __future__ import annotations

import math
import unittest

from portal_core.robot.navigation import (NoRouteError, OccupancyGrid, plan, route_length, simplify)


def grid_from(rows: list[str], *, cell_m: float = 1.0, x0: float = 0.0, y0: float = 0.0) -> OccupancyGrid:
    """Build a grid from a picture. Row 0 is the LOWEST y, so the text reads like the map looks."""
    nx, ny = len(rows[0]), len(rows)
    assert all(len(r) == nx for r in rows), 'ragged picture'
    return OccupancyGrid(x0=x0, y0=y0, cell_m=cell_m, nx=nx, ny=ny,
                         blocked=''.join(r.replace('.', '0').replace('#', '1') for r in rows))


class GridTests(unittest.TestCase):
    def test_cells_outside_the_map_count_as_blocked(self):
        """Unmapped floor is not known to be walkable; planning through it would invent free space."""
        g = grid_from(['..', '..'])
        self.assertFalse(g.occupied(0, 0))
        for cell in ((-1, 0), (0, -1), (2, 0), (0, 2)):
            self.assertTrue(g.occupied(*cell), cell)

    def test_index_and_centre_round_trip(self):
        g = grid_from(['..', '..'], cell_m=0.5, x0=-1.0, y0=2.0)
        self.assertEqual(g.index_of(-1.0, 2.0), (0, 0))
        self.assertEqual(g.index_of(-0.4, 2.6), (1, 1))
        x, y = g.centre_of(0, 0)
        self.assertAlmostEqual(x, -0.75)
        self.assertAlmostEqual(y, 2.25)

    def test_inflation_grows_obstacles_by_the_radius(self):
        g = grid_from(['.....', '.....', '..#..', '.....', '.....'])
        wide = g.inflate(1.0)
        self.assertTrue(wide.occupied(2, 2))
        for cell in ((1, 2), (3, 2), (2, 1), (2, 3)):
            self.assertTrue(wide.occupied(*cell), f'{cell} should be inflated')
        self.assertFalse(wide.occupied(0, 0), 'inflation must not fill the whole map')

    def test_inflation_is_round_not_square(self):
        """A square footprint would refuse diagonal gaps the robot can actually walk through."""
        g = grid_from(['.....', '.....', '..#..', '.....', '.....'])
        wide = g.inflate(1.0)
        self.assertFalse(wide.occupied(1, 1), 'the diagonal neighbour is further than the radius')

    def test_a_radius_below_one_cell_changes_nothing(self):
        g = grid_from(['.#.', '...'])
        self.assertIs(g.inflate(0.0), g)

    def test_nearest_free_finds_a_cell_beside_a_blocked_position(self):
        """A waypoint deliberately close to the cart has its own centre inflated; that is normal."""
        g = grid_from(['...', '.#.', '...'])
        found = g.nearest_free(1.5, 1.5, 2.0)
        self.assertIsNotNone(found)
        self.assertFalse(g.occupied(*found))

    def test_nearest_free_gives_up_rather_than_search_forever(self):
        g = grid_from(['###', '###', '###'])
        self.assertIsNone(g.nearest_free(1.5, 1.5, 2.0))

    def test_a_wrong_sized_picture_is_refused(self):
        with self.assertRaises(ValueError):
            OccupancyGrid(0, 0, 1.0, 3, 3, '0' * 8)


class PlanningTests(unittest.TestCase):
    def test_open_floor_gives_a_straight_route(self):
        g = grid_from(['.....', '.....', '.....'])
        route = plan(g, (0.5, 0.5), (4.5, 0.5))
        self.assertEqual(route, [(0.5, 0.5), (4.5, 0.5)], 'nothing in the way needs no corners')

    def test_the_route_goes_around_a_wall_not_through_it(self):
        g = grid_from(['..#..',
                       '..#..',
                       '..#..',
                       '.....'])
        route = plan(g, (0.5, 0.5), (4.5, 0.5))
        self.assertGreater(len(route), 2, 'a detour needs at least one corner')
        # Every segment must stay clear of the wall.
        for a, b in zip(route, route[1:]):
            steps = max(1, int(math.dist(a, b) / 0.2))
            for s in range(steps + 1):
                t = s / steps
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                self.assertFalse(g.occupied(*g.index_of(x, y)), f'route crosses the wall at {x:.2f},{y:.2f}')
        self.assertGreater(route_length(route), 4.0, 'going around is longer than the straight line')

    def test_a_blocked_goal_is_refused_rather_than_approximated(self):
        """Walking the straight line into the obstacle is worse than saying it cannot be reached."""
        g = grid_from(['.....',
                       '#####',
                       '.....'])
        with self.assertRaises(NoRouteError):
            plan(g, (0.5, 0.5), (0.5, 2.5), snap_radius_m=0.4)

    def test_the_route_keeps_the_exact_endpoints_it_was_given(self):
        """The caller commanded those positions; the grid is only how the robot gets between them."""
        g = grid_from(['.....', '.....', '.....'])
        start, goal = (0.37, 0.42), (4.11, 2.08)
        route = plan(g, start, goal)
        self.assertEqual(route[0], start)
        self.assertEqual(route[-1], goal)

    def test_no_diagonal_squeeze_between_two_blocked_cells(self):
        """Cutting that corner would clip both obstacles, which inflation was meant to prevent."""
        g = grid_from(['.#.',
                       '#..',
                       '...'])
        # (0,2) to (2,0) must not pass through the gap between (1,2) and (0,1).
        route = plan(g, (0.5, 2.5), (2.5, 0.5))
        for a, b in zip(route, route[1:]):
            steps = max(1, int(math.dist(a, b) / 0.1))
            for s in range(steps + 1):
                t = s / steps
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                self.assertFalse(g.occupied(*g.index_of(x, y)))

    def test_an_unreachable_goal_names_the_problem(self):
        g = grid_from(['...',
                       '###',
                       '...'])
        with self.assertRaises(NoRouteError) as caught:
            plan(g, (0.5, 0.5), (0.5, 2.5), snap_radius_m=0.1)
        self.assertIn('not connected', str(caught.exception))

    def test_a_shortest_route_is_returned(self):
        """A* with an admissible heuristic: the detour must not be longer than it has to be."""
        g = grid_from(['.....',
                       '.....',
                       '.....'])
        route = plan(g, (0.5, 1.5), (4.5, 1.5))
        self.assertAlmostEqual(route_length(route), 4.0, places=6)


class SimplifyTests(unittest.TestCase):
    def test_collinear_points_collapse_to_the_ends(self):
        g = grid_from(['.....', '.....'])
        pts = [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5), (3.5, 0.5)]
        self.assertEqual(simplify(pts, g), [(0.5, 0.5), (3.5, 0.5)])

    def test_a_corner_is_kept_when_the_shortcut_is_blocked(self):
        """A wall between the ends: the turn around it has to survive simplification."""
        g = grid_from(['.....',
                       '.###.',
                       '.....'])
        # Up the left side, across the top, down the right: the direct line crosses the wall.
        pts = [(0.5, 0.5), (0.5, 1.5), (0.5, 2.5), (2.5, 2.5), (4.5, 2.5), (4.5, 1.5), (4.5, 0.5)]
        out = simplify(pts, g)
        self.assertGreater(len(out), 2, 'the turn must survive')
        self.assertEqual(out[0], pts[0])
        self.assertEqual(out[-1], pts[-1])
        for a, b in zip(out, out[1:]):
            steps = max(1, int(math.dist(a, b) / 0.1))
            for s in range(steps + 1):
                t = s / steps
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                self.assertFalse(g.occupied(*g.index_of(x, y)),
                                 f'simplified route crosses the wall at {x:.2f},{y:.2f}')

    def test_a_clear_diagonal_shortcut_is_taken(self):
        """Simplification exists to remove per-cell steps; a clear diagonal is one straight walk."""
        g = grid_from(['..#',
                       '..#',
                       '...'])
        pts = [(0.5, 0.5), (0.5, 1.5), (0.5, 2.5), (1.5, 2.5), (2.5, 2.5)]
        self.assertEqual(simplify(pts, g), [(0.5, 0.5), (2.5, 2.5)])

    def test_duplicates_are_dropped(self):
        """A repeated point would add a mission phase that is satisfied the moment it starts."""
        g = grid_from(['...', '...'])
        pts = [(0.5, 0.5), (0.5, 0.5), (2.5, 0.5)]
        self.assertEqual(simplify(pts, g), [(0.5, 0.5), (2.5, 0.5)])

    def test_short_inputs_are_returned_unchanged(self):
        g = grid_from(['...'])
        self.assertEqual(simplify([(0.5, 0.5)], g), [(0.5, 0.5)])
        self.assertEqual(simplify([(0.5, 0.5), (2.5, 0.5)], g), [(0.5, 0.5), (2.5, 0.5)])


if __name__ == '__main__':
    unittest.main()
