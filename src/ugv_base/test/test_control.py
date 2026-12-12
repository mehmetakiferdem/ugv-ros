import pytest

from ugv_base.control import SlewLimiter, WheelSpeedController


def test_slew_limiter_ramps():
    ramp = SlewLimiter(1.0)
    assert ramp.step(1.0, 0.1) == pytest.approx(0.1)
    for _ in range(20):
        ramp.step(1.0, 0.1)
    assert ramp.value == pytest.approx(1.0)


def test_zero_target_gives_zero_and_resets():
    pid = WheelSpeedController(50, 200, 1.0, 0.5)
    pid.update(0.3, 0.0, 0.02)
    assert pid.integral != 0.0
    assert pid.update(0.0, 0.2, 0.02) == 0.0
    assert pid.integral == 0.0


def test_feedforward_only_at_steady_state():
    pid = WheelSpeedController(50, 200, 1.0, 0.5)
    assert pid.update(0.25, 0.25, 0.02) == pytest.approx(50.0)


def test_anti_windup_when_saturated():
    pid = WheelSpeedController(50, 200, 1.0, 0.5)
    for _ in range(500):
        duty = pid.update(0.5, 0.0, 0.02)   # motor stalled
    assert duty == pytest.approx(100.0)
    assert pid.ki * pid.integral < 50.0


def test_min_duty_and_no_reverse_braking():
    pid = WheelSpeedController(50, 0, 1.0, 0.5, min_duty=15.0)
    assert pid.update(0.01, 0.0, 0.02) == pytest.approx(15.0)
    # Spinning too fast: the correction should coast instead of pushing in reverse.
    assert pid.update(0.05, 0.5, 0.02) == 0.0


def test_closed_loop_converges_on_simple_motor():
    pid = WheelSpeedController(60, 300, 1.0, 0.5)
    speed = 0.0
    for _ in range(300):
        duty = pid.update(0.3, speed, 0.02)
        # The real motor is 10% weaker and has an 8% dead band
        effective = 0.0 if abs(duty) < 8 else duty
        speed += (effective / 100 * 0.45 - speed) * 0.2
    assert speed == pytest.approx(0.3, abs=0.01)


def test_integral_authority_is_limited_when_measurement_drops():
    # The speed measurement stays at zero for 2 s (battery sagged / encoder went
    # silent): the duty rises at most kp*error + i_limit above the feedforward
    # the target needs.
    pid = WheelSpeedController(60, 300, 1.0, 0.8, i_limit=30.0)
    for _ in range(100):
        duty = pid.update(0.3, 0.0, 0.02)
    assert pid.ki * pid.integral == pytest.approx(30.0)
    assert duty == pytest.approx(37.5 + 60 * 0.3 + 30.0)   # 85.5%, not 100%


def test_turn_survives_measurement_dropout():
    # W + A: left 0.30, right 0.50 target; the duties stay different even while
    # the measurement is low.
    left = WheelSpeedController(60, 300, 1.0, 0.8, i_limit=30.0)
    right = WheelSpeedController(60, 300, 1.0, 0.8, i_limit=30.0)
    for _ in range(100):
        dl = left.update(0.30, 0.0, 0.02)
        dr = right.update(0.50, 0.0, 0.02)
    assert dr - dl > 10.0


def test_torque_limit_caps_duty_once_turning():
    pid = WheelSpeedController(60, 300, 1.0, 0.88, min_duty=30, i_limit=60, max_excess=30)
    for _ in range(50):                       # stuck: the integral builds up
        pid.update(0.3, 0.0, 0.02)
    stuck = pid.update(0.3, 0.0, 0.02)
    assert stuck > 60                          # full duty available to break free
    moving = pid.update(0.3, 0.1, 0.02)        # broke free at 0.1 m/s
    back_emf = 0.1 / 0.88 * 100
    assert moving <= back_emf + 30 + 1e-6
    # back-calculation: the integral now matches the limited duty, no push afterwards
    again = pid.update(0.3, 0.1, 0.02)
    assert again <= back_emf + 30 + 1e-6


def test_torque_limit_off_by_default_and_below_breakaway():
    pid = WheelSpeedController(60, 300, 1.0, 0.88, min_duty=30, i_limit=60)
    for _ in range(50):
        pid.update(0.3, 0.0, 0.02)
    assert pid.update(0.3, 0.1, 0.02) > 0.1 / 0.88 * 100 + 30
    limited = WheelSpeedController(60, 300, 1.0, 0.88, min_duty=30, i_limit=60, max_excess=30)
    for _ in range(50):
        limited.update(0.3, 0.0, 0.02)
    assert limited.update(0.3, 0.02, 0.02) > 0.02 / 0.88 * 100 + 30


def test_torque_limit_reverse():
    pid = WheelSpeedController(60, 300, 1.0, 0.88, min_duty=30, i_limit=60, max_excess=30)
    for _ in range(50):
        pid.update(-0.3, 0.0, 0.02)
    duty = pid.update(-0.3, -0.1, 0.02)
    assert duty >= -0.1 / 0.88 * 100 - 30 - 1e-6


def test_torque_limit_can_be_skipped_for_turns_and_reversing():
    def run(limit):
        pid = WheelSpeedController(60, 300, 1.0, 0.88, min_duty=30, i_limit=60, max_excess=40)
        for _ in range(50):                    # skidding on the spot: wound up
            pid.update(0.3, 0.0, 0.02, limit_torque=limit)
        return pid.update(0.3, 0.1, 0.02, limit_torque=limit)
    cap = 0.1 / 0.88 * 100 + 40
    assert run(True) <= cap + 1e-6
    assert run(False) > cap
