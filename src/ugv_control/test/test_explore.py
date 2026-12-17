import math

from ugv_control.explore import ExploreConfig, Explorer
from ugv_control.safety import Footprint, LidarPose

BODY = Footprint(front=0.12, rear=0.07, half_width=0.115)
N = 360
INC = 2 * math.pi / N


def make(cfg=None, yaw=0.0):
    return Explorer(cfg or ExploreConfig(), BODY, LidarPose(0.0, 0.0, yaw))


def scan(walls, default=math.inf):
    """walls: function(angle in base frame, rad) -> range [m] (or inf)."""
    ranges = []
    for i in range(N):
        a = -math.pi + i * INC
        ranges.append(walls(a) if walls(a) is not None else default)
    return ranges


def feed(ex, ranges):
    ex.set_scan(ranges, -math.pi, INC, 0.05, 12.0)


def wall_ahead(distance):
    """A flat wall across the robot's path at x = distance."""
    def f(a):
        c = math.cos(a)
        return distance / c if c > 1e-3 else None
    return f


def test_open_space_cruises_straight():
    ex = make()
    feed(ex, scan(lambda a: None))
    linear, angular = ex.step(0.0)
    assert linear > 0.15 and abs(angular) < 1e-6
    assert ex.status() == 'cruise'


def hallway(width, end):
    """Side walls at y = ±width/2 and an end wall at x = end."""
    def f(a):
        c, s = math.cos(a), math.sin(a)
        hits = []
        if abs(s) > 1e-6:
            hits.append(width / 2 / abs(s))
        if c > 1e-6:
            hits.append(end / c)
        return min(hits) if hits else None
    return f


def test_slows_down_as_the_way_closes():
    ex = make()
    feed(ex, scan(hallway(0.6, 0.12 + 0.5)))    # 0.5 m between the front edge and the end wall
    linear, _ = ex.step(0.0)
    assert 0.0 < linear < ex.cfg.speed


def test_steers_towards_the_open_side():
    # wall ahead and to the right, open to the left
    def walls(a):
        if -math.pi / 2 < a < math.radians(20):
            return 0.12 + 0.35
        return None
    ex = make()
    feed(ex, scan(walls))
    _, angular = ex.step(0.0)
    assert angular > 0.0                          # left


def test_lidar_mounted_backwards_is_handled():
    ex = make(yaw=math.pi)

    # the robot faces a close wall in its own frame; in the lidar frame it is at 180 deg
    def lidar_frame(a):
        return wall_ahead(0.12 + 0.1)(a + math.pi)
    feed(ex, scan(lidar_frame))
    assert ex.front_clearance() < 0.15


def test_own_parts_inside_the_footprint_are_ignored():
    ex = make()
    feed(ex, scan(lambda a: 0.08 if abs(a) < 0.2 else None))   # cable inside the body
    assert ex.front_clearance() == math.inf


def test_closed_box_backs_up_then_rotates_then_gets_stuck():
    cfg = ExploreConfig(max_recoveries=2, rotate_timeout=1.0, backup_time=0.5)
    ex = make(cfg)
    feed(ex, scan(lambda a: 0.46))               # surrounded: ~0.33 m free ahead
    t = 0.0
    linear, _ = ex.step(t)
    # rear corridor: ~0.45 - 0.07 = 0.38 > stop_distance -> back up first
    assert ex.state == 'backup' and linear < 0.0
    states = set()
    for _ in range(200):
        t += 0.1
        ex.step(t, measured_speed=0.0)
        states.add(ex.state)
        if ex.state == 'stuck':
            break
    assert {'rotate', 'stuck'} <= states
    assert ex.step(t + 1) == (0.0, 0.0)
    ex.reset()
    assert ex.state == 'cruise'


def test_rotate_keeps_its_direction_until_open():
    ex = make()
    feed(ex, scan(wall_ahead(0.12 + 0.1)))
    ex.state = 'rotate'
    ex.since = 0.0
    ex.turn_dir = -1.0
    _, angular = ex.step(0.5)
    assert angular < 0.0                          # does not flip direction
    feed(ex, scan(lambda a: None))                # way ahead now open
    ex.step(0.6)
    assert ex.state == 'cruise'


def test_wheels_not_turning_starts_a_recovery():
    cfg = ExploreConfig(stuck_time=1.0)
    ex = make(cfg)
    feed(ex, scan(lambda a: None))
    t = 0.0
    for _ in range(15):
        ex.step(t, measured_speed=0.0)
        t += 0.1
    assert ex.state in ('backup', 'rotate')
    assert 'wheels' in ex.status()


def test_blocked_ahead_turns_to_an_open_side_instead_of_standing_still():
    # armchair right at the nose (2026-12-12), open only far to the left
    def walls(a):
        if -math.pi / 2 <= a <= math.radians(60):
            return 0.12 + 0.05
        return None
    ex = make()
    feed(ex, scan(walls))
    linear, angular = ex.step(0.0)
    # 5 cm from the nose even the side corridors are closed: it must back off (rear is
    # clear), not stand still with (0, 0) as before
    assert (linear, angular) != (0.0, 0.0)
    assert ex.state == 'backup' and linear < 0.0


def test_obstacle_ahead_with_an_open_side_steers_away():
    def walls(a):
        if -math.pi / 2 <= a <= math.radians(25):
            return 0.12 + 0.25
        return None
    ex = make()
    feed(ex, scan(walls))
    _, angular = ex.step(0.0)
    assert ex.state == 'cruise'
    assert angular > 0.0                          # to the open left side


def test_nothing_open_in_the_cruise_window_starts_a_recovery():
    ex = make()
    feed(ex, scan(lambda a: 0.12 + 0.05 if abs(a) <= math.radians(110) else None))
    ex.step(0.0)
    assert ex.state in ('backup', 'rotate')


def test_never_crawls_just_outside_stop_distance():
    ex = make()
    feed(ex, scan(hallway(0.6, 0.12 + ex.cfg.stop_distance + 0.01)))
    linear, _ = ex.step(0.0)
    assert linear >= ex.cfg.min_speed


def test_slow_command_that_does_not_move_is_caught():
    ex = make(ExploreConfig(stuck_time=1.0))
    feed(ex, scan(hallway(0.6, 0.12 + ex.cfg.stop_distance + 0.01)))
    t = 0.0
    for _ in range(15):
        ex.step(t, measured_speed=0.0)
        t += 0.1
    assert ex.state in ('backup', 'rotate')
