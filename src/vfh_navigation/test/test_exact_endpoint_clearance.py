"""Verify route recovery from a safe pose in a conservatively inflated cell."""

import numpy as np
import pytest

from vfh_navigation.astar_planner import plan, plan_with_tracking_margin
from vfh_navigation.grid_map import GridMap


@pytest.mark.parametrize('occupied', [-1, 100])
def test_exact_endpoint_connects_to_free_graph_nodes(occupied):
    values = np.zeros((40, 60))
    values[9] = occupied
    grid = GridMap.from_data(values.ravel(), 60, 40, .05, safe_radius=.43)
    edge, interior = (1.025, .94), (2.025, 1.525)
    cell = grid.world_to_grid(edge)
    center = grid.grid_to_world(cell)
    assert grid.cell_status(cell) == 'insufficient_clearance'
    assert not grid.segment_clear(center, center)

    for start, goal in ((edge, interior), (interior, edge)):
        result = plan(grid, start, goal)
        assert result.status == 'success'
        assert result.path[0] == start and result.path[-1] == goal
        assert grid.path_clear(result.path)
        assert all(grid.is_free(grid.world_to_grid(point)) for point in result.path[1:-1])

    unsafe = (edge[0], .92)
    assert not grid.segment_clear(unsafe, edge)
    assert plan(grid, unsafe, interior).status == 'start_insufficient_clearance'
    assert plan(grid, interior, unsafe).status == 'goal_insufficient_clearance'


def test_route_prefers_clearance_for_tracking_when_space_allows():
    values = np.zeros((80, 120))
    values[36:44, 56:64] = 100
    grid = GridMap.from_data(values.ravel(), 120, 80, .05, safe_radius=.43)
    preferred = GridMap.from_data(values.ravel(), 120, 80, .05, safe_radius=.53)
    start, goal = (1., 2.), (5., 2.)
    assert not preferred.path_clear(plan(grid, start, goal).path)

    result = plan_with_tracking_margin(grid, start, goal, .10)
    assert result.status == 'success'
    assert preferred.path_clear(result.path)


def test_route_uses_required_clearance_in_a_narrow_passage():
    values = np.zeros((80, 120))
    values[:, 60] = 100
    values[30:49, 60] = 0
    grid = GridMap.from_data(values.ravel(), 120, 80, .05, safe_radius=.43)
    preferred = GridMap.from_data(values.ravel(), 120, 80, .05, safe_radius=.53)
    start, goal = (1., 1.975), (5., 1.975)
    assert plan(preferred, start, goal).status == 'unreachable'

    result = plan_with_tracking_margin(grid, start, goal, .10)
    assert result.status == 'success'
    assert grid.path_clear(result.path)
