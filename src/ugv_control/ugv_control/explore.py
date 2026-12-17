"""Reactive exploration: drives around on its own and keeps clear of obstacles
(pure logic, no ROS; ROS wrapper: explore_node).

Per scan, every candidate heading gets a clearance: how far the robot could drive
in that direction before its front edge reaches a point in a corridor as wide as
the body (+ side_margin). Points inside the body footprint are the robot's own
parts and are ignored, as in safety.corridor_gap.

States
  cruise   picks the heading within ±max_heading with the best score
             min(clearance, horizon) - turn_penalty * |heading| - change_penalty * |change|
           (the change penalty keeps it from swaying between two equal gaps), steers
           to it and slows down as the way ahead closes. Beyond turn_in_place it
           turns on the spot first.
  backup   recovery 1: reverses slowly if the rear is clear (backup_distance)
  rotate   recovery 2: turns towards the most open direction of the whole scan and
           keeps turning in that direction (no back-and-forth) until the way ahead
           is open (open_distance)
  stuck    too many recoveries within recovery_window: stops and waits for the
           operator (re-selecting the mode resets it)
A recovery starts when the way ahead is closed (front clearance < stop_distance and
no heading in the cruise window is open), or when the wheels do not turn although
the robot is commanded forward (stuck_time): an obstacle below the lidar plane.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class ExploreConfig:
    speed: float = 0.20               # cruise speed [m/s]
    min_speed: float = 0.08           # slower than this the wheels do not move on the ground
    turn_speed: float = 1.0           # [rad/s]
    k_heading: float = 1.5            # angular = k_heading * heading error
    stop_distance: float = 0.35       # front clearance that starts a recovery [m]
    slow_distance: float = 0.80       # full speed beyond this clearance [m]
    open_distance: float = 0.60       # clearance that ends a rotate recovery [m]
    horizon: float = 2.0              # clearances beyond this count the same [m]
    max_heading: float = math.radians(100)
    heading_step: float = math.radians(5)
    turn_in_place: float = math.radians(50)
    turn_penalty: float = 0.3         # [m per rad]
    change_penalty: float = 0.2       # [m per rad]
    side_margin: float = 0.03         # [m]
    backup_speed: float = 0.10        # [m/s]
    backup_distance: float = 0.25     # [m]
    backup_time: float = 3.0          # [s]
    rotate_timeout: float = 8.0       # [s]
    stuck_time: float = 2.0           # [s] commanded forward, wheels still
    stuck_speed: float = 0.02         # [m/s]
    max_recoveries: int = 4
    recovery_window: float = 30.0     # [s]


class Explorer:

    def __init__(self, config: ExploreConfig, body, lidar):
        self.cfg = config
        self.body = body
        self.lidar = lidar
        n = int(round(math.pi / config.heading_step))
        self.headings = np.arange(-n, n + 1) * config.heading_step        # -pi .. pi
        self.cruise = np.abs(self.headings) <= config.max_heading + 1e-9
        self.points = np.zeros((0, 2))
        self.clearance = np.full(len(self.headings), math.inf)
        self.reset()

    def reset(self):
        self.state = 'cruise'
        self.reason = ''
        self.heading = 0.0
        self.turn_dir = 1.0
        self.since = None
        self.backed = 0.0
        self.still_since = None
        self.recoveries = []
        self.last_time = None

    # --- perception ---
    def set_scan(self, ranges, angle_min, angle_increment, range_min=0.0,
                 range_max=math.inf):
        r = np.asarray(ranges, dtype=float)
        a = self.lidar.yaw + angle_min + np.arange(len(r)) * angle_increment
        ok = np.isfinite(r) & (r > range_min) & (r < range_max)
        r, a = r[ok], a[ok]
        x = self.lidar.x + r * np.cos(a)
        y = self.lidar.y + r * np.sin(a)
        own = ((x <= self.body.front) & (x >= -self.body.rear)
               & (np.abs(y) <= self.body.half_width))
        self.points = np.column_stack([x[~own], y[~own]])
        self.clearance = self._clearances()

    def _clearances(self):
        if len(self.points) == 0:
            return np.full(len(self.headings), math.inf)
        c, s = np.cos(self.headings)[:, None], np.sin(self.headings)[:, None]
        px, py = self.points[:, 0][None, :], self.points[:, 1][None, :]
        along = px * c + py * s
        across = -px * s + py * c
        lane = self.body.half_width + self.cfg.side_margin
        blocked = (along > 0.0) & (np.abs(across) <= lane)
        gap = np.where(blocked, along - self.body.front, np.inf)
        return np.maximum(gap.min(axis=1), 0.0)

    def front_clearance(self) -> float:
        return float(self.clearance[len(self.headings) // 2])

    def rear_clearance(self) -> float:
        """Free distance behind the rear edge, in a body-wide corridor."""
        if len(self.points) == 0:
            return math.inf
        x, y = self.points[:, 0], self.points[:, 1]
        lane = self.body.half_width + self.cfg.side_margin
        behind = (x < 0.0) & (np.abs(y) <= lane)
        if not behind.any():
            return math.inf
        return float(max((-x[behind]).min() - self.body.rear, 0.0))

    def open_cruise(self):
        """Cruise-window headings with at least stop_distance free."""
        return self.cruise & (self.clearance >= self.cfg.stop_distance)

    def best_cruise_heading(self):
        """Best open heading in the cruise window, or None if none is open. Closed
        headings are not candidates: with them a blocked heading 0 (score 0) beat open
        side headings once their turn penalty was subtracted, and the robot stood still."""
        cfg = self.cfg
        candidates = self.open_cruise()
        if not candidates.any():
            return None
        score = (np.minimum(self.clearance, cfg.horizon)
                 - cfg.turn_penalty * np.abs(self.headings)
                 - cfg.change_penalty * np.abs(self.headings - self.heading))
        score = np.where(candidates, score, -np.inf)
        return float(self.headings[int(np.argmax(score))])

    def most_open_heading(self) -> float:
        """The most open direction of the whole scan; on a tie the current turn side."""
        best = np.minimum(self.clearance, self.cfg.horizon)
        top = best.max()
        candidates = self.headings[best >= top - 1e-6]
        side = candidates[np.sign(candidates) == self.turn_dir]
        pool = side if len(side) else candidates
        return float(pool[np.argmin(np.abs(pool))])

    # --- decision ---
    def step(self, now: float, measured_speed: float = 0.0):
        """Returns (linear, angular)."""
        dt = 0.0 if self.last_time is None else max(0.0, now - self.last_time)
        self.last_time = now
        if self.state == 'stuck':
            return 0.0, 0.0
        if self.state == 'backup':
            return self._backup(now, dt, measured_speed)
        if self.state == 'rotate':
            return self._rotate(now)
        return self._cruise(now, measured_speed)

    def _cruise(self, now, measured_speed):
        cfg = self.cfg
        front = self.front_clearance()
        heading = self.best_cruise_heading()
        if heading is None:
            return self._start_recovery(now, 'way ahead closed')
        self.heading = heading
        if abs(heading) > cfg.turn_in_place or front < cfg.stop_distance:
            linear = 0.0
        else:
            span = max(cfg.slow_distance - cfg.stop_distance, 1e-6)
            scale = min(max((front - cfg.stop_distance) / span, 0.0), 1.0)
            # Never crawl: below min_speed the wheels stall and the robot hovered just
            # outside stop_distance for good (2026-12-12, 0.009 m/s commanded).
            linear = max(cfg.speed * scale * math.cos(heading), cfg.min_speed)
        angular = max(-cfg.turn_speed, min(cfg.turn_speed, cfg.k_heading * heading))
        if abs(angular) < 0.3 and linear == 0.0 and heading != 0.0:
            angular = math.copysign(0.3, heading)     # enough to actually turn on the spot
        if heading:
            self.turn_dir = math.copysign(1.0, heading)

        if linear > 0.02 and abs(measured_speed) < cfg.stuck_speed:
            if self.still_since is None:
                self.still_since = now
            elif now - self.still_since > cfg.stuck_time:
                return self._start_recovery(now, 'wheels not turning')
        else:
            self.still_since = None
        return linear, angular

    def _start_recovery(self, now, reason):
        cfg = self.cfg
        self.recoveries = [t for t in self.recoveries if now - t <= cfg.recovery_window]
        self.recoveries.append(now)
        self.still_since = None
        if len(self.recoveries) > cfg.max_recoveries:
            self.state = 'stuck'
            self.reason = (f'{len(self.recoveries)} recoveries in '
                           f'{cfg.recovery_window:.0f} s ({reason})')
            return 0.0, 0.0
        self.reason = reason
        self.since = now
        self.backed = 0.0
        if self.rear_clearance() > cfg.stop_distance:
            self.state = 'backup'
            return -cfg.backup_speed, 0.0
        return self._enter_rotate(now)

    def _backup(self, now, dt, measured_speed):
        cfg = self.cfg
        self.backed += abs(measured_speed) * dt
        if (self.backed >= cfg.backup_distance or now - self.since > cfg.backup_time
                or self.rear_clearance() <= cfg.stop_distance):
            return self._enter_rotate(now)
        return -cfg.backup_speed, 0.0

    def _enter_rotate(self, now):
        target = self.most_open_heading()
        if target:
            self.turn_dir = math.copysign(1.0, target)
        self.state = 'rotate'
        self.since = now
        return 0.0, self.turn_dir * self.cfg.turn_speed

    def _rotate(self, now):
        cfg = self.cfg
        if self.front_clearance() >= cfg.open_distance:
            self.state = 'cruise'
            self.heading = 0.0
            return 0.0, 0.0
        if now - self.since > cfg.rotate_timeout:
            return self._start_recovery(now, 'no open direction found')
        return 0.0, self.turn_dir * cfg.turn_speed

    def status(self) -> str:
        if self.state in ('backup', 'rotate', 'stuck'):
            return f'{self.state}: {self.reason}'
        return 'cruise'
