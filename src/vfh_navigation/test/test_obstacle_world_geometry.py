"""Keep S4 challenging while preserving a route for the full safe footprint."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from vfh_navigation.astar_planner import plan
from vfh_navigation.grid_map import GridMap
from vfh_navigation.models import NavigationConfig, Pose2D
import yaml


@pytest.fixture(scope='module')
def obstacle_world():
    """Rasterize S4 collision boxes, including conservative cell overlap."""
    bringup = Path(__file__).resolve().parents[2]/'my_robot_bringup'
    scenario = yaml.safe_load((bringup/'config/scenarios/obstacle_world.yaml').read_text())
    world = ET.parse(bringup/'worlds'/scenario['world']).getroot().find('world')
    resolution = .05
    yy, xx = np.mgrid[-5.5:5.5:resolution, -5.5:5.5:resolution]
    xx, yy = xx+resolution/2, yy+resolution/2
    values = np.zeros(xx.shape, dtype=int)
    for model in world.findall('model'):
        size = model.find('link/collision/geometry/box/size')
        if size is None:
            continue
        pose = [float(v) for v in model.find('pose').text.split()]
        size = [float(v) for v in size.text.split()]
        assert pose[5] == 0  # These fixtures use axis-aligned boxes.
        occupied = ((abs(xx-pose[0]) <= size[0]/2+resolution/2) &
                    (abs(yy-pose[1]) <= size[1]/2+resolution/2))
        values[occupied] = 100
    grid = GridMap.from_data(values.ravel(), values.shape[1], values.shape[0],
                             resolution, Pose2D(-5.5, -5.5),
                             NavigationConfig().safe_radius)
    return scenario, world, grid


def test_s4_preserves_obstacles_arena_and_goal(obstacle_world):
    scenario, world, _ = obstacle_world
    obstacles = [m for m in world.findall('model') if m.get('name').startswith('obstacle_')]
    assert len(obstacles) == 3
    for model in obstacles:
        for kind in ('collision', 'visual'):
            size = model.find(f'link/{kind}/geometry/box/size')
            assert [float(v) for v in size.text.split()] == [.5, .5, 1.0]
    for name, xy in [('north_wall', (0, 5)), ('south_wall', (0, -5)),
                     ('east_wall', (5, 0)), ('west_wall', (-5, 0))]:
        wall = world.find(f"model[@name='{name}']")
        assert tuple(float(v) for v in wall.find('pose').text.split()[:2]) == xy
        expected = [10.0, .2, 1.0] if xy[0] == 0 else [.2, 10.0, 1.0]
        for kind in ('collision', 'visual'):
            size = wall.find(f'link/{kind}/geometry/box/size')
            assert [float(v) for v in size.text.split()] == expected
    assert scenario['initial_pose'] == [0.0, 0.0, 0.0]
    assert (scenario['goal']['x'], scenario['goal']['y']) == (4.0, 0.0)


def test_s4_has_safe_detour_but_no_direct_goal_shortcut(obstacle_world):
    scenario, _, grid = obstacle_world
    start = tuple(scenario['initial_pose'][:2])
    goal = scenario['goal']['x'], scenario['goal']['y']
    assert not grid.segment_clear(start, goal)
    result = plan(grid, start, goal)
    assert result.status == 'success'
    assert grid.path_clear(result.path)
    assert max(abs(y) for x, y in result.path) > NavigationConfig().safe_radius+.25
