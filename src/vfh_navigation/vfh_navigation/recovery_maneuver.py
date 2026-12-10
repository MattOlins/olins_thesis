"""Bounded rotation and forward travel when navigation stalls."""

import math

from .controller import LocalResult
from .geometry import wrap_angle
from .models import VelocityCommand


class RecoveryManeuver:
    """Pivot toward an escape heading and move using fresh VFH evidence."""

    MAX_DURATION = 12.0
    ESCAPE_DISTANCE = 0.30
    HEADING_TOLERANCE = math.radians(8)
    SETTLED_YAW_RATE = math.radians(8)

    def __init__(self, config, pose, target, heading_index, *, reference_yaw=None,
                 reference_position=None):
        self.start = pose
        yaw = pose.yaw if reference_yaw is None else reference_yaw
        x, y = (pose.x, pose.y) if reference_position is None else reference_position
        bearing = math.atan2(target[1] - y, target[0] - x)
        side = -1 if math.sin(bearing - yaw) < -1e-9 else 1
        offsets = (side * math.pi / 2, -side * math.pi / 2, side * math.pi)
        self.heading = wrap_angle(yaw + offsets[heading_index])
        self.direction = math.cos(self.heading), math.sin(self.heading)
        distance = self.ESCAPE_DISTANCE + config.lookahead_distance
        self.target = (pose.x + distance * self.direction[0],
                       pose.y + distance * self.direction[1])
        self.elapsed = 0.0
        self.phase = 'turning'
        self.stop_reason = None
        self.forward_issued = False

    def _stop(self, controller, reason, histogram=None):
        return LocalResult(controller.velocity.stop(), reason, histogram=histogram), self.phase

    def _finish(self, controller, phase, reason, histogram=None):
        self.phase, self.stop_reason = phase, reason
        return self._stop(controller, reason, histogram)

    def step(self, controller, scan, pose, yaw_rate, dt):
        """Return the bounded escape command and current maneuver phase."""
        if self.stop_reason is not None:
            return controller.stop(self.stop_reason), self.phase
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw, yaw_rate, dt)) or dt <= 0:
            return self._finish(controller, 'failed', 'recovery_invalid_input')
        self.elapsed += dt
        if self.elapsed >= self.MAX_DURATION - 1e-9:
            return self._finish(controller, 'failed', 'recovery_timeout')

        error = wrap_angle(self.heading - pose.yaw)
        if (self.phase == 'turning' and abs(error) <= self.HEADING_TOLERANCE and
                abs(yaw_rate) <= self.SETTLED_YAW_RATE):
            self.phase = 'escaping'
        try:
            if self.phase == 'turning':
                histogram = controller.observe(scan, pose, dt)
            else:
                local = controller.step(scan, pose, yaw_rate, self.target, dt)
                histogram = local.histogram
        except (TypeError, ValueError, OverflowError):
            return self._stop(controller, 'recovery_invalid_scan')
        if histogram is None or not histogram.forward_observed:
            return self._stop(controller, 'recovery_unknown_clearance', histogram)
        if histogram.clearance <= 0 or any(
                math.dist((pose.x, pose.y), hit[:2]) <= controller.config.robot_radius
                for hit in controller.obstacle_memory.values()):
            # A moving obstruction can clear before this attempt expires.
            return self._stop(controller, 'recovery_footprint_obstructed', histogram)

        if self.phase == 'turning':
            # Rotation sweeps the physical footprint in place. Use the shared
            # angular limits while withholding forward motion until aligned.
            command, _ = controller.velocity.command(error, error, yaw_rate, histogram, dt)
            return LocalResult(VelocityCommand(0.0, command.angular), 'recovery_turning',
                               histogram=histogram), self.phase

        advance = ((pose.x - self.start.x) * self.direction[0] +
                   (pose.y - self.start.y) * self.direction[1])
        if self.forward_issued and advance >= self.ESCAPE_DISTANCE:
            return self._finish(controller, 'succeeded', 'recovery_displaced', histogram)
        self.forward_issued |= local.command.linear > 0.0
        return local, self.phase
