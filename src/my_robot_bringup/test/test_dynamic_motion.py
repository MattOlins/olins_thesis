"""Validate dynamic schedules, collidable fixtures, and ROS-service fault handling."""

from concurrent.futures import Future
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from my_robot_bringup.dynamic_motion import load_trajectories, ObstacleTrajectory
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


def trajectory(frames=None, repeat=False):
    """Create a compact pure trajectory fixture."""
    return ObstacleTrajectory.from_config({
        'model': 'box', 'repeat': repeat,
        'keyframes': frames or [[0, 0, 0, .5, 0], [2, 2, 0, .5, 0]],
    })


def test_motion_interpolation_hold_completion_and_angle_wrap():
    schedule = trajectory([[0, 0, 0, .5, 3], [2, 2, 0, .5, -3],
                           [4, 2, 0, .5, -3]])
    pose, cycle = schedule.sample(1)
    assert pose == pytest.approx((1, 0, .5, math.pi))
    assert cycle == 0
    assert schedule.sample(3)[0] == pytest.approx((2, 0, .5, -3))
    assert schedule.sample(100)[0] == pytest.approx((2, 0, .5, -3))


def test_closed_loop_repeats_without_teleporting():
    schedule = trajectory([[0, 0, 0, .5, 0], [2, 2, 0, .5, 0],
                           [4, 0, 0, .5, 0]], repeat=True)
    assert schedule.sample(5) == ((1, 0, .5, 0), 1)
    assert schedule.sample(4) == ((0, 0, .5, 0), 1)


@pytest.mark.parametrize('frames', [
    [[1, 0, 0, .5, 0], [2, 2, 0, .5, 0]],
    [[0, 0, 0, .5, 0], [0, 2, 0, .5, 0]],
    [[0, 0, 0, .5, 0], [2, math.nan, 0, .5, 0]],
    [[0, 0, 0, .5, 0], [2, 2, 0, .5]],
])
def test_invalid_schedule_is_rejected(frames):
    with pytest.raises(ValueError):
        trajectory(frames)


def test_open_repeat_and_duplicate_models_are_rejected():
    with pytest.raises(ValueError):
        trajectory(repeat=True)
    config = {'model': 'same', 'keyframes': [[0, 0, 0, .5, 0], [1, 1, 0, .5, 0]]}
    with pytest.raises(ValueError):
        load_trajectories({'obstacles': [config, config]})


@pytest.mark.parametrize('name,fixed_count,mover_count', [
    ('dynamic_crossing', 0, 1),
    ('dynamic_head_on', 0, 1),
    ('dynamic_blocker', 4, 2),
])
def test_dynamic_fixtures_preserve_arena_and_collisions(name, fixed_count, mover_count):
    scenario = yaml.safe_load((ROOT/'config/scenarios'/f'{name}.yaml').read_text())
    motion = yaml.safe_load((ROOT/scenario['dynamic_obstacles']).read_text())
    schedules = load_trajectories(motion)
    world = ET.parse(ROOT/'worlds'/scenario['world']).getroot().find('world')
    baseline = ET.parse(ROOT/'worlds/open_field.sdf').getroot().find('world')
    static_models = {m.get('name'): ET.canonicalize(ET.tostring(m), strip_text=True)
                     for m in baseline.findall('model')}
    models = {m.get('name'): m for m in world.findall('model')}
    interior = models.keys() - static_models.keys() - {item.model for item in schedules}
    assert len(interior) == fixed_count
    assert len(schedules) == mover_count
    for model, content in static_models.items():
        assert ET.canonicalize(ET.tostring(models[model]), strip_text=True) == content
    assert scenario['initial_pose'] == [0, 0, 0]
    assert scenario['goal'] == {'frame': 'map', 'x': 4., 'y': 0.}
    fixed_boxes = []
    for model_name in interior:
        model = models[model_name]
        assert model.find('static').text == 'true'
        x, y, _, _, _, yaw = [float(v) for v in model.find('pose').text.split()]
        assert yaw == 0
        collision = model.find('link/collision/geometry/box/size')
        visual = model.find('link/visual/geometry/box/size')
        assert collision.text == visual.text
        width, depth, _ = [float(v) for v in collision.text.split()]
        assert abs(x)+width/2 < 4.9
        assert abs(y)+depth/2 < 4.9
        fixed_boxes.append((x, y, width, depth))
    for schedule, obstacle in zip(schedules, motion['obstacles']):
        model = models[schedule.model]
        assert model.find('static').text == 'true'
        parked = [float(v) for v in model.find('pose').text.split()]
        assert parked[:3] == obstacle['parked_pose'][:3]
        assert abs(parked[1]) > 5.5  # Behind the arena wall during mapping.
        collision = model.find('link/collision/geometry/box/size')
        visual = model.find('link/visual/geometry/box/size')
        assert collision.text == visual.text
        assert [float(v) for v in collision.text.split()] == obstacle['size']
        width, depth, _ = obstacle['size']
        for t in range(401):
            pose, _ = schedule.sample(t/10)
            x, y, _, yaw = pose
            assert yaw == 0
            assert abs(x)+width/2 < 4.9
            assert abs(y)+depth/2 < 4.9
            assert all(abs(x-box_x) >= (width+box_width)/2 or
                       abs(y-box_y) >= (depth+box_depth)/2
                       for box_x, box_y, box_width, box_depth in fixed_boxes)


def test_pose_service_rejection_and_timeout_are_latched():
    from my_robot_bringup.dynamic_obstacles import DynamicObstacles
    model = trajectory()
    future = Future()
    future.set_result(SimpleNamespace(success=False))
    node = SimpleNamespace(pending={'box': (future, 0, (0, 0, .5, 0), 0)},
                           timeout=2., state='WAITING')
    errors = []
    node.fail = errors.append
    DynamicObstacles.update_obstacle(node, model, 1., 1.)
    assert errors == ['pose_service_rejected:box']
    future = Future()
    node.pending = {'box': (future, 0, (0, 0, .5, 0), 0)}
    DynamicObstacles.update_obstacle(node, model, 3., 3.)
    assert errors[-1] == 'pose_service_timeout:box'
    assert future.cancelled()


def test_readiness_trigger_and_clock_reset_forget_obsolete_requests():
    from my_robot_bringup.dynamic_obstacles import DynamicObstacles
    node = SimpleNamespace(activation_requested=False)
    values = [SimpleNamespace(key='state', value='WAITING'),
              SimpleNamespace(key='reason', value='waiting_dynamic_obstacles')]
    message = SimpleNamespace(status=[SimpleNamespace(name='navigation', values=values)])
    DynamicObstacles.navigation_callback(node, message)
    assert node.activation_requested
    future = Future()
    node.pending = {'box': (future, 0, (), 0)}
    node.acknowledged, node.cycles = {'box': ()}, {'box': 1}
    DynamicObstacles.reset(node)
    assert future.cancelled()
    assert not node.pending and not node.acknowledged and not node.cycles
    assert node.start_time is None and not node.activation_requested
    assert node.state == 'WAITING'
