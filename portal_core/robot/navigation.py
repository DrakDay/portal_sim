"""Plan a route for the robot around the room's obstacles. Pure: no Isaac, no pxr, no truth.

Until 2026-12-18 the mission drove straight at each waypoint: `command_for` turned towards the target and
walked, which is all that was needed while the dock and both inspection points sat on one open stretch of
floor. With the points the user placed on the measured floor plan that no longer holds -- the route from
the dock to the first waypoint has to pass the track bed, and the second waypoint sits beyond the end of
the rails, so a straight line between them runs through the ballast.

The grid this plans on is an occupancy map of the room at the robot's own body height, built from the
same unified mesh the physics uses (sim/scene_builder/robot/occupancy.py). Obstacles are inflated by the
robot's half-width plus its gait error before the search, so a path that exists is one the robot can
actually follow rather than one that fits a point.

A* on a 4/8-connected grid, not a sampling planner: the map is small (a few thousand cells), the room is
static, and a deterministic result is worth more here than optimality -- the same configuration has to
produce the same route every run, so a failure can be reproduced.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

# (dx, dy, cost). Diagonals cost sqrt(2) so the path does not prefer staircases to straight lines.
_STEPS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


class NoRouteError(Exception):
    """No free path exists between two points on the inflated grid.

    Raised rather than returning an approximate route: "the robot cannot get there" is a fact the caller
    has to act on -- by moving a waypoint, by accepting a tighter clearance, or by not dispatching -- and
    silently returning the straight line would walk it into the obstacle the inflation exists to avoid.
    """


@dataclass(frozen=True)
class OccupancyGrid:
    """Occupied cells of the room at body height, in the portal frame.

    `blocked` is row-major, `ny` rows of `nx` characters, '1' where something stands in the body band.
    The same string form the floor-plan export uses, so one map serves the picker page and the planner.
    """

    x0: float
    y0: float
    cell_m: float
    nx: int
    ny: int
    blocked: str

    def __post_init__(self):
        if len(self.blocked) != self.nx * self.ny:
            raise ValueError(f'blocked has {len(self.blocked)} cells, expected {self.nx * self.ny}')

    def index_of(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor((x - self.x0) / self.cell_m)),
                int(math.floor((y - self.y0) / self.cell_m)))

    def centre_of(self, i: int, j: int) -> tuple[float, float]:
        return (self.x0 + (i + 0.5) * self.cell_m, self.y0 + (j + 0.5) * self.cell_m)

    def inside(self, i: int, j: int) -> bool:
        return 0 <= i < self.nx and 0 <= j < self.ny

    def occupied(self, i: int, j: int) -> bool:
        """Outside the mapped area counts as occupied: unmapped floor is not known to be walkable."""
        if not self.inside(i, j):
            return True
        return self.blocked[j * self.nx + i] == '1'

    def inflate(self, radius_m: float) -> 'OccupancyGrid':
        """Grow every obstacle by `radius_m`, so the robot can be planned for as a point.

        The radius is the robot's half-width plus the distance its gait may stray from the commanded
        path; a route through the result has that clearance along its whole length.
        """
        r = int(math.ceil(radius_m / self.cell_m))
        if r <= 0:
            return self
        disc = [(di, dj) for di in range(-r, r + 1) for dj in range(-r, r + 1)
                if di * di + dj * dj <= r * r]
        out = bytearray(b'0' * (self.nx * self.ny))
        for j in range(self.ny):
            row = j * self.nx
            for i in range(self.nx):
                if self.blocked[row + i] != '1':
                    continue
                for di, dj in disc:
                    ii, jj = i + di, j + dj
                    if 0 <= ii < self.nx and 0 <= jj < self.ny:
                        out[jj * self.nx + ii] = ord('1')
        return OccupancyGrid(self.x0, self.y0, self.cell_m, self.nx, self.ny, out.decode('ascii'))

    def nearest_free(self, x: float, y: float, max_radius_m: float) -> tuple[int, int] | None:
        """The closest free cell to a point, within a radius. None when everything near it is blocked.

        Needed because a commanded position is a point the robot's *centre* should reach, and inflation
        can mark that centre blocked while the position is still reachable -- a waypoint deliberately
        close to the cart is the normal case, not an error.
        """
        i0, j0 = self.index_of(x, y)
        if not self.occupied(i0, j0):
            return (i0, j0)
        r_max = int(math.ceil(max_radius_m / self.cell_m))
        for r in range(1, r_max + 1):
            best, best_d = None, None
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    if max(abs(di), abs(dj)) != r:
                        continue
                    i, j = i0 + di, j0 + dj
                    if self.occupied(i, j):
                        continue
                    d = di * di + dj * dj
                    if best_d is None or d < best_d:
                        best, best_d = (i, j), d
            if best is not None:
                return best
        return None


def plan(grid: OccupancyGrid, start: tuple[float, float], goal: tuple[float, float],
         *, snap_radius_m: float = 0.5) -> list[tuple[float, float]]:
    """A* from `start` to `goal` in portal-frame metres; returns the waypoints of the route.

    The returned route starts at `start` and ends at `goal` exactly, whatever cells were used to reach
    them: the caller commanded those positions, and the grid is only how the robot gets between them.
    """
    si = grid.nearest_free(*start, snap_radius_m)
    gi = grid.nearest_free(*goal, snap_radius_m)
    if si is None:
        raise NoRouteError(f'no free cell within {snap_radius_m} m of the start {start}')
    if gi is None:
        raise NoRouteError(f'no free cell within {snap_radius_m} m of the goal {goal}')
    if si == gi:
        return [start, goal]

    def h(a: tuple[int, int]) -> float:
        """Octile distance in METRES, to match g. Exact for these eight moves, so it never overestimates
        and A* still returns a shortest route."""
        dx, dy = abs(a[0] - gi[0]), abs(a[1] - gi[1])
        lo, hi = (dx, dy) if dx < dy else (dy, dx)
        return ((hi - lo) + math.sqrt(2) * lo) * grid.cell_m

    open_heap = [(h(si), 0.0, si)]
    came: dict[tuple[int, int], tuple[int, int]] = {}
    best: dict[tuple[int, int], float] = {si: 0.0}
    seen: set[tuple[int, int]] = set()
    while open_heap:
        _f, g, cur = heapq.heappop(open_heap)
        if cur in seen:
            continue
        seen.add(cur)
        if cur == gi:
            return _route(grid, came, cur, start, goal)
        i, j = cur
        for di, dj, step in _STEPS:
            nxt = (i + di, j + dj)
            if nxt in seen or grid.occupied(*nxt):
                continue
            # No cutting a corner diagonally between two blocked cells.
            if di and dj and (grid.occupied(i + di, j) or grid.occupied(i, j + dj)):
                continue
            ng = g + step * grid.cell_m
            if ng < best.get(nxt, math.inf):
                best[nxt] = ng
                came[nxt] = cur
                heapq.heappush(open_heap, (ng + h(nxt), ng, nxt))
    raise NoRouteError(f'no route from {start} to {goal}: the free space between them is not connected')


def _route(grid, came, end, start, goal) -> list[tuple[float, float]]:
    cells = [end]
    while cells[-1] in came:
        cells.append(came[cells[-1]])
    cells.reverse()
    pts = [grid.centre_of(*c) for c in cells]
    return simplify([start] + pts + [goal], grid)


def simplify(points: list[tuple[float, float]], grid: OccupancyGrid) -> list[tuple[float, float]]:
    """Drop intermediate points the robot can walk past in a straight line.

    A* returns one point per cell, which would have the mission stop and re-aim every 5 cm. Keeping only
    the corners turns the route into the few headings the gait actually has to hold.
    """
    if len(points) <= 2:
        return list(points)
    out = [points[0]]
    anchor = 0
    for k in range(2, len(points)):
        if not _clear(grid, points[anchor], points[k]):
            out.append(points[k - 1])
            anchor = k - 1
    out.append(points[-1])
    # Consecutive duplicates add a phase that is already satisfied.
    deduped = [out[0]]
    for p in out[1:]:
        if math.dist(p, deduped[-1]) > 1e-9:
            deduped.append(p)
    return deduped


def _clear(grid: OccupancyGrid, a: tuple[float, float], b: tuple[float, float]) -> bool:
    """Is the straight segment a->b free of occupied cells? Sampled at half a cell."""
    d = math.dist(a, b)
    steps = max(1, int(math.ceil(d / (grid.cell_m * 0.5))))
    for s in range(steps + 1):
        t = s / steps
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t
        if grid.occupied(*grid.index_of(x, y)):
            return False
    return True


def route_length(points: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
