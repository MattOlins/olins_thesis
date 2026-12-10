"""Validate experiment measurements and guaranteed owned-process cleanup."""

import csv
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml

try:
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from nav_msgs.msg import Odometry
    import rclpy
    from thesis_test.comparison_runner import best_effort_stop, EpisodeObserver
    from thesis_test.comparison_runner import stop_process, write_csv
    from thesis_test import comparison_runner
except ModuleNotFoundError:
    pytest.skip('ROS Python modules unavailable', allow_module_level=True)


def test_owned_process_is_stopped():
    process = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                               start_new_session=True, stderr=subprocess.DEVNULL)
    stop_process(process)
    assert process.poll() is not None


def test_context_shutdown_during_stop_does_not_abort_cleanup(monkeypatch):
    def invalid_context(message):
        raise RuntimeError('publisher context became invalid')

    observer = SimpleNamespace(stop_pub=SimpleNamespace(publish=invalid_context))
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    best_effort_stop(observer)


def test_csv_preserves_union_of_diagnostic_fields(tmp_path):
    path = tmp_path/'navigation.csv'
    write_csv(path, [{'state': 'TRACKING'}, {'state': 'FAILED', 'reason': 'stuck'}])
    rows = list(csv.DictReader(path.open()))
    assert rows[0]['reason'] == ''
    assert rows[1]['reason'] == 'stuck'


def test_recovery_snapshot_keeps_other_ros_parameters(tmp_path):
    source = tmp_path/'params.yaml'
    source.write_text("""# Custom ROS parameters
vfh_node:
  ros__parameters:
    recovery_enabled: true
    max_linear_speed: 0.2
/**:
  ros__parameters:
    recovery_enabled: false
    use_sim_time: true
other_node:
  ros__parameters:
    recovery_enabled: true
""")
    original = source.read_bytes()
    destination = tmp_path/'trial.yaml'

    assert comparison_runner.snapshot_navigation_params(source, destination, None) is False
    assert destination.read_bytes() == original

    assert comparison_runner.snapshot_navigation_params(source, destination, True) is True
    config = yaml.safe_load(destination.read_text())
    assert config['vfh_node']['ros__parameters'] == {
        'recovery_enabled': True, 'max_linear_speed': .2}
    assert config['/**']['ros__parameters'] == {'recovery_enabled': True, 'use_sim_time': True}
    assert config['other_node']['ros__parameters'] == {'recovery_enabled': True}
    assert source.read_bytes() == original


def test_distance_clearance_and_stuck_metrics_are_independent():
    rclpy.init()
    observer = EpisodeObserver()
    try:
        message = Odometry()
        observer.odom_callback(message)
        # Pre-navigation settling must not count as navigation distance.
        message.pose.pose.position.x = 1.0
        observer.odom_callback(message)
        assert observer.path_length == 0
        status = DiagnosticStatus(name='navigation')
        status.values = [KeyValue(key=k, value=v) for k, v in {
            'state': 'TRACKING', 'reason': 'ok', 'observed_clearance': '.45',
            'turn_reversals': '2',
        }.items()]
        diagnostics = DiagnosticArray(status=[status])
        observer.state_callback(diagnostics)
        message.pose.pose.position.y = 1.0
        observer.odom_callback(message)
        assert observer.path_length == pytest.approx(1.0)
        assert observer.minimum_clearance == pytest.approx(.45)
        assert observer.turn_reversals == 2
        status.values = [KeyValue(key=k, value=v) for k, v in {
            'state': 'REPLANNING', 'reason': 'stuck', 'observed_clearance': 'nan',
        }.items()]
        observer.state_callback(diagnostics)
        observer.state_callback(diagnostics)
        assert observer.stuck_events == 1
        assert observer.minimum_clearance == pytest.approx(.45)
        assert observer.recovery['recovery_attempts'] == 0
        assert observer.diagnostics[-1]['recovery_enabled'] == 'false'
    finally:
        observer.destroy_node()
        rclpy.shutdown()


def test_recovery_diagnostics_start_timing_and_keep_episode_totals():
    rclpy.init()
    observer = EpisodeObserver(recovery_enabled=True)
    status = DiagnosticStatus(name='navigation')
    message = DiagnosticArray(status=[status])

    def publish(state, reason, **fields):
        status.values = [KeyValue(key=key, value=value) for key, value in {
            'state': state, 'reason': reason, **fields,
        }.items()]
        observer.state_callback(message)

    try:
        message.header.stamp.sec = 5
        publish('RECOVERING', 'stuck', recovery_enabled='true', recovery_phase='turning',
                recovery_attempts='3', recovery_successes='1', recovery_failures='2',
                recovery_obstacle_failures='2', recovery_obstacle_id='obstacle_1')
        assert observer.started == 5
        assert observer.stuck_events == 1
        assert observer.diagnostics[-1]['recovery_obstacle_failures'] == 2
        publish('RECOVERING', 'recovery_turning', recovery_attempts='4',
                recovery_obstacle_failures='0', recovery_obstacle_id='obstacle_2')
        publish('FAILED', 'recovery_failed_same_obstacle', recovery_attempts='3',
                recovery_failures='3', recovery_obstacle_failures='1', recovery_phase='failed')
        assert observer.reason == 'recovery_failed_same_obstacle'
        assert observer.recovery == {
            'recovery_enabled': True, 'recovery_attempts': 4, 'recovery_successes': 1,
            'recovery_failures': 3, 'recovery_obstacle_failures': 1,
            'recovery_obstacle_id': 'obstacle_2', 'recovery_phase': 'failed',
        }
    finally:
        observer.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('flags,override', [([], None), (['--recovery'], True),
                                            (['--no-recovery'], False)])
def test_default_suite_runs_requested_s1_through_s4(tmp_path, monkeypatch, flags, override):
    """Exercise default case selection against the real scenario manifests."""
    source = Path(__file__).resolve().parents[2]
    expected = [('S1', 'single_obstacle'), ('S2', 'corridor'),
                ('S3', 'u_world'), ('S4', 'obstacle_world')]
    for test_id, name in expected:
        manifest = source/'my_robot_bringup/config/scenarios'/(name+'.yaml')
        scenario = yaml.safe_load(manifest.read_text())
        assert scenario['test_id'] == test_id
        saved = tmp_path/scenario['saved_pose_graph']
        saved.parent.mkdir(parents=True, exist_ok=True)
        for extension in ('.posegraph', '.data'):
            Path(str(saved)+extension).touch()
    selected = []

    def episode(manifest, mode, trial, args):
        assert args.recovery is override
        scenario = yaml.safe_load(manifest.read_text())
        selected.append((scenario['test_id'], scenario['name']))
        return {'scenario': scenario['name'], 'test_id': scenario['test_id']}

    monkeypatch.setattr(comparison_runner, 'get_package_share_directory',
                        lambda package: str(source/package))
    monkeypatch.setattr(comparison_runner, 'run_episode', episode)
    monkeypatch.setattr(comparison_runner.rclpy, 'init', lambda: None)
    monkeypatch.setattr(comparison_runner.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(comparison_runner.rclpy, 'shutdown', lambda: None)
    comparison_runner.main(['--modes', 'vfh', '--trials', '1',
                            '--maps-dir', str(tmp_path), '--output', str(tmp_path/'results'),
                            *flags])
    assert selected == expected


def test_recovery_flags_are_mutually_exclusive(tmp_path, monkeypatch):
    monkeypatch.setattr(comparison_runner, 'get_package_share_directory', lambda _: str(tmp_path))
    with pytest.raises(SystemExit) as exc:
        comparison_runner.main(['--output', str(tmp_path), '--recovery', '--no-recovery'])
    assert exc.value.code == 2


def test_dynamic_heartbeat_gates_readiness_and_detects_motion_failure():
    """A missing or lost actor driver cannot count as a successful dynamic trial."""
    rclpy.init()
    observer = EpisodeObserver(require_dynamic=True, dynamic_timeout=1.0)
    try:
        observer.seen_scan = observer.seen_odom = observer.seen_map = True
        observer.sim_time = 10.0
        assert not observer.dynamic_ready()
        assert not observer.ready()
        assert observer.dynamic_failure() is None  # Startup readiness handles absence.
        message = DiagnosticArray(status=[DiagnosticStatus(name='dynamic_obstacles')])
        message.header.stamp.sec = 10
        message.status[0].values = [KeyValue(key=k, value=v) for k, v in {
            'state': 'ACTIVE', 'reason': 'moving', 'poses': '{"box":[2,0,.5,0]}',
        }.items()]
        observer.dynamic_callback(message)
        assert observer.dynamic_ready()
        assert observer.dynamic_failure() is None
        assert observer.motion_diagnostics[-1]['poses'] == '{"box":[2,0,.5,0]}'
        observer.sim_time = 11.1
        assert not observer.dynamic_ready()
        assert observer.dynamic_failure() == 'dynamic_obstacle_diagnostics_stale_or_inactive'
        message.status[0].values = [KeyValue(key='state', value='FAILED'),
                                    KeyValue(key='reason', value='pose_service_timeout')]
        observer.dynamic_callback(message)
        assert observer.dynamic_failure() == 'dynamic_obstacles_failed: pose_service_timeout'
        observer.require_dynamic = False
        assert observer.dynamic_ready()
        assert observer.dynamic_failure() is None
    finally:
        observer.destroy_node()
        rclpy.shutdown()


def test_dynamic_episode_copies_schedule_records_motion_and_enables_driver(tmp_path, monkeypatch):
    """Exercise logging and launch wiring without launching a simulator."""
    share = tmp_path/'bringup'
    for relative in ('worlds/test.sdf', 'urdf/my_robot.urdf',
                     'config/mapper_params_online_async.yaml', 'config/dynamics/test.yaml'):
        path = share/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('fixture')
    scenario_file = tmp_path/'scenario.yaml'
    scenario_file.write_text(yaml.safe_dump({
        'name': 'dynamic_test', 'test_id': 'D1', 'world': 'test.sdf',
        'saved_pose_graph': 'maps/test', 'dynamic_obstacles': 'config/dynamics/test.yaml',
        'timeout': 30.,
    }))
    saved = tmp_path/'maps/test'
    saved.parent.mkdir()
    for suffix in ('.posegraph', '.data'):
        Path(str(saved)+suffix).write_text('map fixture')
    params = tmp_path/'params.yaml'
    params.write_text('vfh_node:\n  ros__parameters:\n    recovery_enabled: true\n')
    args = SimpleNamespace(output=tmp_path/'results', maps_dir=tmp_path,
                           params_file=params, dynamic_timeout=1., headless=True,
                           readiness_timeout=60., recovery=False)
    actor_diagnostics = [{'sim_time': 2., 'state': 'ACTIVE', 'poses': '{}'}]
    observer = SimpleNamespace(
        sim_time=3., started=1., first_clock=0., state='SUCCEEDED', reason='goal_reached',
        path_length=1., minimum_clearance=.3, turn_reversals=0, stuck_events=0,
        recovery={'recovery_enabled': False, 'recovery_attempts': 0, 'recovery_successes': 0,
                  'recovery_failures': 0, 'recovery_obstacle_failures': 0,
                  'recovery_obstacle_id': '', 'recovery_phase': ''},
        dynamic_state='ACTIVE', motion_diagnostics=actor_diagnostics,
        trajectory=[], diagnostics=[], ready=lambda: True, dynamic_failure=lambda: None,
        destroy_node=lambda: None)
    commands = []

    def construct_observer(**kwargs):
        assert kwargs == {'require_dynamic': True, 'dynamic_timeout': 1.,
                          'recovery_enabled': False}
        return observer

    def start_process(command, **kwargs):
        commands.append(command)
        return SimpleNamespace(poll=lambda: None)

    monkeypatch.setattr(comparison_runner, 'EpisodeObserver', construct_observer)
    monkeypatch.setattr(comparison_runner, 'get_package_share_directory', lambda _: str(share))
    monkeypatch.setattr(comparison_runner.subprocess, 'Popen', start_process)
    monkeypatch.setattr(comparison_runner, 'best_effort_stop', lambda _: None)
    monkeypatch.setattr(comparison_runner, 'stop_process', lambda _: None)
    monkeypatch.setattr(comparison_runner.rclpy, 'spin_once', lambda *a, **kw: None)
    monkeypatch.setattr(comparison_runner.rclpy, 'ok', lambda: True)
    result = comparison_runner.run_episode(scenario_file, 'vfh_astar', 1, args)
    directory = args.output/'dynamic_test/vfh_astar/trial_001'
    assert result['outcome'] == 'SUCCEEDED'
    assert result['recovery_enabled'] is False
    assert result['recovery_attempts'] == 0
    assert result['dynamic_obstacles_enabled']
    assert result['dynamic_diagnostic_samples'] == 1
    assert (directory/'dynamic_obstacles.yaml').read_text() == 'fixture'
    launched_scenario = yaml.safe_load((directory/'scenario.yaml').read_text())
    assert launched_scenario['dynamic_obstacles'] == str(directory/'dynamic_obstacles.yaml')
    assert (directory/'scenario_source.yaml').read_text() == scenario_file.read_text()
    assert 'ACTIVE' in (directory/'dynamic_obstacles.csv').read_text()
    assert '/dynamic_obstacle_state' in commands[0]
    assert 'dynamic_obstacles_enabled:=true' in commands[1]
    trial_params = directory/'vfh_params.yaml'
    assert f'params_file:={trial_params}' in commands[1]
    assert yaml.safe_load(trial_params.read_text())['vfh_node']['ros__parameters'] == {
        'recovery_enabled': False}
    metadata = json.loads((directory/'metadata.json').read_text())
    assert metadata['recovery_enabled'] is False
    assert metadata['config_hash'] == comparison_runner.file_hash(trial_params)
    assert metadata['config_hash'] != comparison_runner.file_hash(params)
    assert metadata['dynamic_config_hash'] == comparison_runner.file_hash(
        share/'config/dynamics/test.yaml')
    assert metadata['dynamic_config_snapshot'] == 'dynamic_obstacles.yaml'
    assert metadata['launch_scenario_hash'] == comparison_runner.file_hash(
        directory/'scenario.yaml')


@pytest.mark.parametrize('suite,expected', [
    ('dynamic', ['dynamic_crossing', 'dynamic_head_on', 'dynamic_blocker']),
    ('all', ['single_obstacle', 'corridor', 'u_world', 'obstacle_world',
             'dynamic_crossing', 'dynamic_head_on', 'dynamic_blocker']),
])
def test_suite_selection_preserves_order(tmp_path, monkeypatch, suite, expected):
    """Choose all dynamic comparisons without requiring repetitive scenario arguments."""
    share = tmp_path/'bringup'
    manifests = share/'config/scenarios'
    manifests.mkdir(parents=True)
    saved = tmp_path/'map'
    for suffix in ('.posegraph', '.data'):
        Path(str(saved)+suffix).touch()
    for name in expected:
        (manifests/(name+'.yaml')).write_text(yaml.safe_dump({
            'name': name, 'saved_pose_graph': str(saved)}))
    selected = []

    def episode(manifest, mode, trial, args):
        selected.append(manifest.stem)
        return {'scenario': manifest.stem}

    monkeypatch.setattr(comparison_runner, 'get_package_share_directory',
                        lambda _: str(share))
    monkeypatch.setattr(comparison_runner, 'run_episode', episode)
    monkeypatch.setattr(comparison_runner.rclpy, 'init', lambda: None)
    monkeypatch.setattr(comparison_runner.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(comparison_runner.rclpy, 'shutdown', lambda: None)
    comparison_runner.main(['--suite', suite, '--modes', 'vfh', '--trials', '1',
                            '--output', str(tmp_path/'results')])
    assert selected == expected
