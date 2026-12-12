import math

from ugv_base.tilt import apply_cut, rotate, rotation_rpy, TiltGuard

G = 9.81
FLIPPED = (math.pi, 0.0, 0.0)     # the kit's IMU mount (robot.yaml imu.roll)


def imu_reading(nose_up_deg, nose_up_rate_deg=0.0, mount=FLIPPED):
    """What a mount-rotated IMU reads with the robot pitched nose up (base_link)."""
    t = math.radians(nose_up_deg)
    accel_base = [G * math.sin(t), 0.0, G * math.cos(t)]
    gyro_base = [0.0, -math.radians(nose_up_rate_deg), 0.0]   # ROS pitch: + = nose down
    inverse = [list(row) for row in zip(*rotation_rpy(*mount))]
    return rotate(inverse, gyro_base), rotate(inverse, accel_base)


def run(guard, angles, dt=0.01, t0=0.0, stationary=False):
    t = t0
    prev = angles[0]
    for a in angles:
        rate = (a - prev) / dt
        prev = a
        gyro, accel = imu_reading(a, rate)
        guard.update(gyro, accel, t, stationary=stationary)
        t += dt
    return t


def test_flipped_mount_level_reads_zero():
    g = TiltGuard(mount_rpy=FLIPPED)
    t = run(g, [0.0] * 100, stationary=True)
    assert abs(g.angle_deg()) < 0.1
    assert g.cut(t) == 0.0


def test_resting_tilt_is_learnt_as_level():
    g = TiltGuard(mount_rpy=FLIPPED)
    t = run(g, [3.0] * 300, stationary=True)
    assert abs(g.angle_deg()) < 0.2
    assert g.cut(t) == 0.0


def test_wheelie_is_cut_with_pd():
    g = TiltGuard(start_deg=6.0, kp=8.0, kd=0.4, mount_rpy=FLIPPED)
    t = run(g, [0.0] * 100, stationary=True)
    lift = [10.0 * i / 20 for i in range(1, 21)]          # 10 deg in 0.2 s (50 deg/s)
    t = run(g, lift, t0=t)
    assert 8.0 < g.angle_deg() < 10.5
    cut = g.cut(t)
    assert cut > 8.0 * (g.angle_deg() - 6.0)              # the D term adds to it
    assert cut <= 100.0


def test_bounce_below_start_is_ignored():
    g = TiltGuard(start_deg=6.0, mount_rpy=FLIPPED)
    t = run(g, [0.0] * 100, stationary=True)
    bounce = [4.0 * math.sin(2 * math.pi * 5 * i * 0.01) for i in range(200)]
    t0 = t
    for i, a in enumerate(bounce):
        run(g, [a], t0=t0 + i * 0.01)
        assert g.cut(t0 + i * 0.01) == 0.0


def test_forward_acceleration_is_not_a_tilt():
    g = TiltGuard(start_deg=6.0, mount_rpy=FLIPPED, fuse_tau=0.2)
    t = run(g, [0.0] * 100, stationary=True)
    gyro, accel = imu_reading(0.0)
    accel_base_x = 2.0                                     # 2 m/s^2 pull-away
    inverse = [list(row) for row in zip(*rotation_rpy(*FLIPPED))]
    accel = rotate(inverse, [accel_base_x, 0.0, G])
    for _ in range(200):
        g.update(gyro, accel, t, forward_accel=accel_base_x)
        t += 0.01
    assert abs(g.angle_deg()) < 0.5


def test_stale_imu_disables_the_guard():
    g = TiltGuard(start_deg=1.0, mount_rpy=FLIPPED)
    t = run(g, [0.0] * 50, stationary=True)
    t = run(g, [i * 0.5 for i in range(11)], t0=t)   # lifts to 5 deg
    assert g.cut(t) > 0.0
    assert g.cut(t + 1.0) == 0.0


def test_apply_cut_never_reverses():
    assert apply_cut(60.0, 20.0) == 40.0
    assert apply_cut(30.0, 50.0) == 0.0
    assert apply_cut(-40.0, 50.0) == -40.0
    assert apply_cut(40.0, 0.0) == 40.0
