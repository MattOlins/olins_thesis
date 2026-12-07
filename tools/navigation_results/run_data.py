"""Read the comparison runner's results and their Gazebo layouts."""

import csv
from dataclasses import dataclass, field
from hashlib import sha256
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
RESULTS_ROOT = PROJECT_ROOT / 'results'
BRINGUP = PROJECT_ROOT / 'src/my_robot_bringup'
SCENARIO_ORDER = (
    'single_obstacle', 'corridor', 'u_world', 'obstacle_world',
    'dynamic_crossing', 'dynamic_head_on', 'dynamic_blocker',
)
MODE_ORDER = ('vfh', 'vfh_astar')


@dataclass(frozen=True)
class Run:
    """A saved trial and its odometry positions in metres."""

    scenario: str
    mode: str
    trial: int
    outcome: str
    summary: dict
    path: Path
    trajectory: np.ndarray


@dataclass
class World:
    """Top-down collision geometry and scheduled mover paths."""

    start: tuple[float, float] | None = None
    goal: tuple[float, float] | None = None
    obstacles: list[tuple[str, np.ndarray]] = field(default_factory=list)
    dynamic_routes: list[tuple[str, np.ndarray]] = field(default_factory=list)
    note: str = ''


def _csv_rows(path):
    try:
        with path.open(newline='', encoding='utf-8-sig') as stream:
            yield from csv.DictReader(stream)
    except (OSError, UnicodeError, csv.Error):
        return


def _mapping(path):
    try:
        source = path.read_text(encoding='utf-8')
        value = json.loads(source) if path.suffix == '.json' else yaml.safe_load(source)
    except (OSError, ValueError, yaml.YAMLError):
        return {}
    return value if isinstance(value, dict) else {}


def _xy(x, y):
    try:
        pair = float(x), float(y)
    except (TypeError, ValueError):
        return None
    return pair if all(math.isfinite(value) for value in pair) else None


def _trajectory(directory):
    points = []
    for row in _csv_rows(directory / 'trajectory.csv'):
        point = _xy(row.get('x'), row.get('y'))
        if point is not None:
            points.append(point)
    return np.asarray(points, dtype=float).reshape(-1, 2)


def batches(root: Path) -> list[Path]:
    """List saved result batches, newest directory first."""
    root = Path(root)
    if not root.is_dir():
        return []
    return sorted(
        (path for path in root.iterdir() if path.is_dir() and (
            (path / 'summary.csv').is_file() or next(path.glob('*/*/trial_*/summary.json'), None)
        )),
        key=lambda path: (path.stat().st_mtime, path.name),
        reverse=True,
    )


def load_batch(path: Path) -> dict[str, list[Run]]:
    """Read completed or interrupted trials, preferring per-trial summaries."""
    path = Path(path).expanduser().resolve()
    if not path.is_dir():
        raise ValueError(f'Results directory does not exist at {path}')
    saved = {}
    for row in _csv_rows(path / 'summary.csv'):
        scenario, mode = row.get('scenario'), row.get('mode')
        if any(not name or name in ('.', '..') or Path(name).name != name
               for name in (scenario, mode)):
            continue
        try:
            trial = int(row['trial'])
        except (KeyError, TypeError, ValueError):
            continue
        saved[scenario, mode, trial] = (row, path / scenario / mode / f'trial_{trial:03d}')

    for summary_path in path.glob('*/*/trial_*/summary.json'):
        row = _mapping(summary_path)
        scenario, mode, directory = summary_path.relative_to(path).parts[:3]
        try:
            trial = int(directory.removeprefix('trial_'))
        except ValueError:
            continue
        if row.get('outcome'):
            saved[scenario, mode, trial] = (row, summary_path.parent)

    found = {}
    for (scenario, mode, trial), (row, directory) in saved.items():
        if row.get('outcome'):
            found.setdefault(scenario, []).append(
                Run(scenario, mode, trial, row['outcome'], row, directory, _trajectory(directory))
            )
    ordered = dict.fromkeys((*SCENARIO_ORDER, *sorted(found)))
    return {
        scenario: sorted(found[scenario], key=lambda run: (
            MODE_ORDER.index(run.mode) if run.mode in MODE_ORDER else len(MODE_ORDER),
            run.mode, run.trial,
        ))
        for scenario in ordered if scenario in found
    }


def _verified_asset(candidates, expected_hash):
    """Prefer preserved copies and validate against the recorded hash when present."""
    for candidate in dict.fromkeys(candidates):
        try:
            contents = candidate.read_bytes()
        except OSError:
            continue
        if not expected_hash or sha256(contents).hexdigest() == expected_hash:
            return contents
    return None


def _apply_pose(points, element):
    """Apply an SDF collision, link or model's local planar pose."""
    pose = element.find('pose')
    if pose is None:
        return points
    x, y, _, roll, pitch, yaw = map(float, (pose.text or '').split())
    if pose.get('degrees') == 'true':
        roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    if pose.get('relative_to') or abs(roll) > 1e-8 or abs(pitch) > 1e-8:
        raise ValueError('The collision layout requires nonplanar or named frame transforms.')
    cosine, sine = math.cos(yaw), math.sin(yaw)
    rotation = np.array(((cosine, -sine), (sine, cosine)))
    return points @ rotation.T + (x, y)


def _obstacle_polygons(contents, moving_models):
    world = ET.fromstring(contents).find('world')
    if world is None:
        raise ValueError('The SDF lacks a world element.')
    obstacles = []
    for model in world.findall('model'):
        name = model.get('name', 'Obstacle')
        if name in moving_models or model.findtext('static', '').strip() not in ('true', '1'):
            continue
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                size = collision.findtext('geometry/box/size')
                if size is None:
                    continue
                width, depth, _ = map(float, size.split())
                corners = np.array(((-1, -1), (1, -1), (1, 1), (-1, 1))) * (width/2, depth/2)
                for frame in (collision, link, model):
                    corners = _apply_pose(corners, frame)
                obstacles.append((name, corners))
    return obstacles


def _motion_routes(contents):
    motion = yaml.safe_load(contents) if contents else {}
    if not isinstance(motion, dict):
        return []
    routes = []
    for obstacle in motion.get('obstacles', []):
        name = obstacle.get('model')
        points = [point for frame in obstacle.get('keyframes', []) if len(frame) >= 3
                  and (point := _xy(frame[1], frame[2])) is not None]
        if name and points:
            routes.append((name, np.asarray(points, dtype=float)))
    return routes


def load_world(runs: list[Run]) -> World:
    """Load geometry for a group of trials that used the same world layout."""
    if not runs:
        return World(note='No saved trials in this environment.')

    world = World()
    metadata = [_mapping(run.path / 'metadata.json') for run in runs]
    world_hashes = {record['world_hash'] for record in metadata if record.get('world_hash')}
    versions = {str(run.summary['world_version']) for run in runs
                if run.summary.get('world_version') not in (None, '')}
    if len(world_hashes) > 1 or len(versions) > 1:
        world.note = 'A shared overlay requires runs from one world layout.'
        return world

    manifest = _mapping(BRINGUP / 'config/scenarios' / f'{runs[0].scenario}.yaml')
    scenario = next((snapshot for run in runs
                     if (snapshot := _mapping(run.path / 'scenario.yaml'))), manifest)
    initial = scenario.get('initial_pose', ())
    goal = scenario.get('goal', {})
    if isinstance(initial, (list, tuple)) and len(initial) >= 2:
        world.start = _xy(*initial[:2])
    if isinstance(goal, dict):
        world.goal = _xy(goal.get('x'), goal.get('y'))

    reference = scenario.get('world')
    if not reference:
        world.note = 'World file unavailable for this batch.'
        return world
    asset = Path(reference)
    archive = runs[0].path.parents[2]
    candidates = [run.path / asset.name for run in runs]
    candidates.append(archive / 'worlds' / asset.name)
    if asset.is_absolute():
        candidates.append(asset)
    if world_hashes or not versions or versions == {str(manifest.get('world_version', 1))}:
        candidates.append(BRINGUP / 'worlds' / asset.name)
    contents = _verified_asset(candidates, next(iter(world_hashes), None))
    if contents is None:
        world.note = 'The matching SDF layout is unavailable for this batch.'
        return world

    motion_reference = scenario.get('dynamic_obstacles')
    moving_models = set()
    if motion_reference:
        sources = [run.path / 'dynamic_obstacles.yaml' for run in runs]
        fallback = BRINGUP / manifest.get('dynamic_obstacles', str(motion_reference))
        sources.append(fallback)
        hashes = {record['dynamic_config_hash'] for record in metadata
                  if record.get('dynamic_config_hash')}
        data = _verified_asset(sources, next(iter(hashes), None)) if len(hashes) <= 1 else None
        try:
            world.dynamic_routes = _motion_routes(data)
            moving_models.update(name for name, _ in world.dynamic_routes)
            if not world.dynamic_routes:
                motion = _mapping(fallback)
                moving_models.update(item.get('model') for item in motion.get('obstacles', []))
                world.note = 'The recorded moving-obstacle schedule is unavailable.'
        except (AttributeError, TypeError, yaml.YAMLError):
            world.note = 'The recorded moving-obstacle schedule could not be read.'
    try:
        world.obstacles = _obstacle_polygons(contents, moving_models)
    except (ET.ParseError, ValueError) as error:
        world.note = str(error)
    if not world_hashes and not world.note:
        world.note = 'Layout shown from the available SDF. This batch has no recorded world hash.'
    return world
