"""Validate that S2 forces a northbound leg and a safe 45-degree final approach."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from vfh_navigation.astar_planner import plan
from vfh_navigation.grid_map import GridMap
from vfh_navigation.models import NavigationConfig, Pose2D
import yaml


@pytest.fixture(scope='module')
def corridor():
    """Conservatively rasterize actual collision boxes, including rotated walls."""
    bringup = Path(__file__).resolve().parents[2]/'my_robot_bringup'
    scenario = yaml.safe_load((bringup/'config/scenarios/corridor.yaml').read_text())
    world = ET.parse(bringup/'worlds'/scenario['world']).getroot().find('world')
    resolution = .05
    origin = Pose2D(-3.5, -3.5)
    yy, xx = np.mgrid[-3.5:8.5:resolution, -3.5:5.5:resolution]
    xx, yy = xx+resolution/2, yy+resolution/2
    values = np.zeros(xx.shape, dtype=int)
    for model in world.findall('model'):
        box = model.find('link/collision/geometry/box/size')
        if box is None:
            continue
        pose = [float(value) for value in model.find('pose').text.split()]
        size = [float(value) for value in box.text.split()]
        dx, dy = xx-pose[0], yy-pose[1]
        c, s = math.cos(pose[5]), math.sin(pose[5])
        padding = math.sqrt(2)*resolution/2
        collision = ((abs(c*dx+s*dy) <= size[0]/2+padding) &
                     (abs(-s*dx+c*dy) <= size[1]/2+padding))
        values[collision] = 100
    grid = GridMap.from_data(values.ravel(), values.shape[1], values.shape[0],
                             resolution, origin, NavigationConfig().safe_radius)
    return scenario, grid


def test_corridor_requires_turn_without_start_to_goal_shortcut(corridor):
    scenario, grid = corridor
    start = tuple(scenario['initial_pose'][:2])
    goal = scenario['goal']['x'], scenario['goal']['y']
    reference = tuple(tuple(point) for point in scenario['reference_route'])
    first_leg = np.subtract(reference[1], reference[0])
    second_leg = np.subtract(reference[2], reference[1])
    assert math.atan2(first_leg[1], first_leg[0]) == pytest.approx(math.pi/2)
    assert math.atan2(second_leg[1], second_leg[0]) == pytest.approx(math.pi/4)
    assert scenario['initial_pose'][2] == pytest.approx(math.pi/2)
    assert reference[0] == start and reference[-1] == goal
    assert grid.path_clear(reference)
    assert not grid.segment_clear(start, goal)


def test_full_footprint_astar_route_uses_both_corridor_legs(corridor):
    scenario, grid = corridor
    start = tuple(scenario['initial_pose'][:2])
    goal = scenario['goal']['x'], scenario['goal']['y']
    result = plan(grid, start, goal)
    assert result.status == 'success'
    assert grid.path_clear(result.path)
    vertical = [(x, y) for x, y in result.path if .5 < y < 2.0]
    diagonal = [(x, y) for x, y in result.path if 4.0 < y < 5.5]
    assert vertical and diagonal
    assert all(abs(x) < .35 for x, y in vertical)
    assert all(abs((y-x)-3.0) < .5 for x, y in diagonal)


@pytest.mark.parametrize('outside', [(-1.5, 1.0), (1.5, 1.0), (0.0, -2.0)])
def test_corridor_walls_and_caps_prevent_outside_bypasses(corridor, outside):
    scenario, grid = corridor
    start = tuple(scenario['initial_pose'][:2])
    assert plan(grid, start, outside).status == 'unreachable'
