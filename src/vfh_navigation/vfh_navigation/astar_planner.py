"""Deterministic eight-connected A* and a single immutable-snapshot worker."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import heapq
import itertools
import math

from .grid_map import GridMap


@dataclass(frozen=True)
class PlannerResult:
    """Explicit search result; successful paths contain map-frame coordinates."""

    status: str
    path: tuple = ()
    expanded: int = 0


def plan(grid, start, goal):
    """Find an optimal grid route without snapping invalid requested endpoints."""
    if grid is None:
        return PlannerResult('invalid_map')
    if not all(math.isfinite(v) for v in (*start, *goal)):
        return PlannerResult('invalid_coordinates')
    start, goal = tuple(start), tuple(goal)
    first, last = grid.world_to_grid(start), grid.world_to_grid(goal)
    exact_endpoints = {}
    for name, cell, point in (('start', first, start), ('goal', last, goal)):
        status = grid.cell_status(cell)
        if status not in ('free', 'insufficient_clearance'):
            return PlannerResult(f'{name}_{status}')
        if not grid.segment_clear(point, point):
            return PlannerResult(f'{name}_insufficient_clearance')
        # A safe off-center pose can connect directly to the grid when its cell
        # center is inflated or cannot be reached with the full footprint.
        if status != 'free' or not grid.segment_clear(point, grid.grid_to_world(cell)):
            exact_endpoints[cell] = point

    if first == last and grid.segment_clear(start, goal):
        return PlannerResult('success', (start,) if start == goal else (start, goal), 1)
    if first == last and exact_endpoints:
        return PlannerResult('invalid_endpoint_connection', expanded=1)

    def waypoint(cell):
        return exact_endpoints[cell] if cell in exact_endpoints else grid.grid_to_world(cell)

    def heuristic(cell):
        dx, dy = abs(cell[0]-last[0]), abs(cell[1]-last[1])
        return max(dx, dy) + (math.sqrt(2)-1)*min(dx, dy)

    serial = itertools.count()
    queue = [(heuristic(first), next(serial), 0.0, first)]
    distance = {first: 0.0}
    parent = {}
    expanded = 0
    while queue:
        _, _, cost, cell = heapq.heappop(queue)
        if cost > distance[cell]+1e-12:
            continue
        expanded += 1
        if cell == last:
            route = [cell]
            while route[-1] != first:
                route.append(parent[route[-1]])
            waypoints = [waypoint(p) for p in reversed(route)]
            # Preserve exact endpoints so the follower reaches the actual requested goal.
            points = [start, *waypoints, goal]
            route = tuple(p for i, p in enumerate(points) if i == 0 or p != points[i-1])
            if not grid.path_clear(route):
                return PlannerResult('invalid_endpoint_connection', expanded=expanded)
            return PlannerResult('success', route, expanded)
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1),
                       (1, 1), (-1, 1), (-1, -1), (1, -1)):
            neighbor = cell[0]+dx, cell[1]+dy
            if neighbor != last and not grid.is_free(neighbor):
                continue
            if dx and dy and (not grid.is_free((cell[0]+dx, cell[1])) or
                              not grid.is_free((cell[0], cell[1]+dy))):
                continue
            tentative = cost + (math.sqrt(2) if dx and dy else 1.0)
            if tentative+1e-12 < distance.get(neighbor, math.inf):
                if not grid.segment_clear(waypoint(cell), waypoint(neighbor)):
                    continue
                distance[neighbor] = tentative
                parent[neighbor] = cell
                heapq.heappush(queue, (
                    tentative+heuristic(neighbor), next(serial), tentative, neighbor))
    return PlannerResult('unreachable', expanded=expanded)


def plan_with_tracking_margin(grid, start, goal, margin):
    """Prefer room for tracking and localization error when the map allows it."""
    if grid is not None and margin > 0:
        preferred = GridMap.from_data(
            grid.values.ravel(), grid.width, grid.height, grid.resolution,
            grid.origin, grid.safe_radius+margin, grid.free_threshold)
        result = plan(preferred, start, goal)
        if result.status == 'success':
            return result
    return plan(grid, start, goal)


class PlanningWorker:
    """Keep at most one running search; only the coordinator consumes its result."""

    def __init__(self, tracking_margin=0.):
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='astar')
        self.future = None
        self.token = None
        self.tracking_margin = tracking_margin

    def submit(self, grid, start, goal, token):
        """Submit a snapshot if the worker has no unfinished request."""
        if self.future is not None:
            return False
        self.token = token
        self.future = self.executor.submit(
            plan_with_tracking_margin, grid, tuple(start), tuple(goal), self.tracking_margin)
        return True

    def poll(self):
        """Return the request token and result once, without blocking the control loop."""
        if self.future is None or not self.future.done():
            return None
        try:
            result = self.future.result()
        except Exception:
            result = PlannerResult('planner_error')
        token = self.token
        self.future = None
        return token, result

    def close(self):
        """Wait for the single bounded grid search during shutdown."""
        self.executor.shutdown(wait=True, cancel_futures=True)
