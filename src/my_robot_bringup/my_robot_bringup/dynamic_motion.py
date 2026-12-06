"""Validated, ROS-independent simulation-time obstacle trajectories."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ObstacleTrajectory:
    """Piecewise linear poses for one collidable Gazebo model."""

    model: str
    keyframes: tuple
    repeat: bool = False

    @classmethod
    def from_config(cls, config):
        """Reject ambiguous names, malformed poses, and discontinuous loops."""
        model = config.get('model', '')
        if not isinstance(model, str) or not model or '/' in model:
            raise ValueError('obstacle model must be a nonempty unscoped name')
        frames = tuple(tuple(float(v) for v in frame) for frame in config['keyframes'])
        if (len(frames) < 2 or any(len(f) != 5 for f in frames) or
                any(not math.isfinite(v) for f in frames for v in f) or
                frames[0][0] != 0 or
                any(a[0] >= b[0] for a, b in zip(frames, frames[1:]))):
            raise ValueError('keyframes must be finite [time,x,y,z,yaw], starting at zero')
        repeat = config.get('repeat', False)
        if not isinstance(repeat, bool):
            raise ValueError('repeat must be a boolean')
        if repeat and frames[0][1:] != frames[-1][1:]:
            raise ValueError('repeating trajectories must close without teleporting')
        return cls(model, frames, repeat)

    def sample(self, elapsed):
        """Return an interpolated [x,y,z,yaw] and completed loop count."""
        elapsed = max(0.0, elapsed)
        duration = self.keyframes[-1][0]
        cycle = int(elapsed/duration) if self.repeat else 0
        time = elapsed % duration if self.repeat else min(elapsed, duration)
        for first, second in zip(self.keyframes, self.keyframes[1:]):
            if time <= second[0]:
                fraction = (time-first[0])/(second[0]-first[0])
                xyz = tuple(a+(b-a)*fraction for a, b in zip(first[1:4], second[1:4]))
                yaw_delta = math.atan2(math.sin(second[4]-first[4]),
                                       math.cos(second[4]-first[4]))
                return (*xyz, first[4]+yaw_delta*fraction), cycle
        return self.keyframes[-1][1:], cycle


def load_trajectories(config):
    """Validate all schedules and reject duplicate model identities."""
    obstacles = tuple(ObstacleTrajectory.from_config(item) for item in config['obstacles'])
    if not obstacles or len({item.model for item in obstacles}) != len(obstacles):
        raise ValueError('obstacles must contain unique model names')
    return obstacles
