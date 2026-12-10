"""Episode-local recovery accounting and LiDAR obstacle association."""

from dataclasses import dataclass
import math
from typing import Optional

from .geometry import inverse_transform, scan_points, transform_point
from .recovery_maneuver import RecoveryManeuver


@dataclass
class ObstacleEncounter:
    """Fixed odom-frame anchor for a local blocking surface."""

    identifier: str
    anchor: tuple
    failures: int = 0


class RecoveryPolicy:
    """Try distinct escape headings and confirm that navigation resumes."""

    attempt_limit = 3

    def __init__(self, config, controller):
        self.config = config
        self.controller = controller
        self.reset()

    def reset(self):
        """Clear obstacle associations and pending attempts at the episode boundary."""
        self.obstacles = []
        self.obstacle: Optional[ObstacleEncounter] = None
        self.attempts = self.successes = self.failures = 0
        self.phase = 'idle'
        self.maneuver = None
        self.reference_pose = None
        self.target = None
        self.heading_index = 0
        self.escape_end = None

    @property
    def active(self):
        return self.phase in ('turning', 'escaping', 'retry')

    def diagnostics(self):
        """Return counters alongside the currently associated obstacle, if observed."""
        return {
            'recovery_enabled': self.config.recovery_enabled,
            'recovery_phase': self.phase,
            'recovery_attempts': self.attempts,
            'recovery_successes': self.successes,
            'recovery_failures': self.failures,
            'recovery_obstacle_id': self.obstacle.identifier if self.obstacle else '',
            'recovery_obstacle_failures': self.obstacle.failures if self.obstacle else 0,
        }

    def _associate(self, scan, pose, target):
        # Associate a nearby hit in the heading or target corridor. The blocking
        # range comes from the same density threshold as the local controller.
        reach = self.config.influence_distance*(1-math.sqrt(self.config.histogram_threshold))
        reach = max(reach, self.config.stop_distance)
        radius = self.config.safe_radius
        local_target = transform_point(target, inverse_transform(pose))
        direction = math.atan2(local_target[1], local_target[0])
        c, s = math.cos(direction), math.sin(direction)
        try:
            _, _, hits = scan_points(scan)
        except (ValueError, OverflowError):
            return None
        candidates = [(x, y) for x, y in hits if
                      math.hypot(x, y) <= reach and
                      ((x >= 0 and abs(y) <= radius) or
                       (x*c+y*s >= 0 and abs(y*c-x*s) <= radius))]
        if not candidates:
            return None
        anchor = transform_point(min(candidates, key=lambda p: math.hypot(*p)), pose)
        nearest = min(self.obstacles, key=lambda item: math.dist(anchor, item.anchor),
                      default=None)
        if nearest is not None and math.dist(anchor, nearest.anchor) <= radius:
            return nearest
        obstacle = ObstacleEncounter(f'obstacle_{len(self.obstacles)+1}', anchor)
        self.obstacles.append(obstacle)
        return obstacle

    def begin(self, scan, pose, target):
        """Start recovery from a newly detected stall and classify any pending attempt."""
        obstacle = self._associate(scan, pose, target)
        same_obstacle = obstacle is not None and obstacle is self.obstacle
        verifying = self.phase == 'verifying'
        if verifying:
            self._fail(obstacle if same_obstacle else None)
            if self.phase == 'failed':
                return
        self.obstacle = obstacle
        if not (verifying and same_obstacle):
            self.reference_pose = pose
            self.target = target
        self.heading_index = obstacle.failures if obstacle else 0
        self.start_attempt(pose)

    def start_attempt(self, pose):
        """Start the next heading from the robot's current position."""
        self.controller.reset(clear_obstacles=False)
        self.maneuver = RecoveryManeuver(
            self.config, pose, self.target, self.heading_index % self.attempt_limit,
            reference_yaw=self.reference_pose.yaw,
            reference_position=(self.reference_pose.x, self.reference_pose.y))
        self.attempts += 1
        self.phase = 'turning'

    def move(self, scan, pose, yaw_rate, dt):
        """Execute one recovery cycle and account for completed maneuvers."""
        local, phase = self.maneuver.step(self.controller, scan, pose, yaw_rate, dt)
        if phase == 'failed':
            self._fail(self.obstacle)
            self.heading_index += 1
        elif phase == 'succeeded':
            self.phase = 'verifying'
            self.escape_end = pose.x, pose.y
        else:
            self.phase = phase
        return local

    def confirm_progress(self, pose, progress):
        """Require odometry displacement as well as normal progress after replanning."""
        if (self.phase == 'verifying' and progress >= self.config.minimum_progress and
                math.dist((pose.x, pose.y), self.escape_end) >= self.config.minimum_progress):
            self.succeed()

    def succeed(self):
        """Record the pending recovery after normal progress or arrival."""
        if self.phase in ('turning', 'escaping', 'verifying'):
            self.successes += 1
            self.phase = 'succeeded'
            self.maneuver = None

    def _fail(self, obstacle):
        self.failures += 1
        self.maneuver = None
        if obstacle is not None:
            obstacle.failures += 1
        self.phase = ('failed' if obstacle and obstacle.failures >= self.attempt_limit
                      else 'retry')
