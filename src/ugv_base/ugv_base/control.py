"""Wheel speed control: acceleration limiter + PI with feedforward."""

import math


class SlewLimiter:
    """Limits the rate of change of the target speed to max_accel [m/s^2]."""

    def __init__(self, max_accel: float):
        self.max_accel = max_accel
        self.value = 0.0

    def step(self, target: float, dt: float) -> float:
        if self.max_accel <= 0.0:
            self.value = target
            return target
        max_step = self.max_accel * dt
        self.value += max(-max_step, min(max_step, target - self.value))
        return self.value

    def reset(self):
        self.value = 0.0


class WheelSpeedController:
    """Converts one wheel's speed [m/s] into a PWM duty percentage [-100, 100].

    duty = kff * target / max_speed * 100 + kp * error + ki * ∫error

    - kff: feedforward; with 1.0 and a correct max_speed the PI only makes
      small corrections and the gains can be kept low.
    - min_duty: the lowest duty that gets the motor moving (static
      friction); measured with hw_check.
    - The integral is not grown while saturated (anti-windup).
    - i_limit: the integral contributes at most this much to the duty [%]. When
      the speed measurement stayed low for a while (battery voltage sags, encoder
      goes silent) the integral used to lock the duty at 100% and wipe out the
      difference between the two wheels (the turn); with the limit it stays at
      feedforward + a small correction.
    - max_excess: torque limit. A DC motor's torque follows the duty above the one
      its speed alone needs (back EMF ~ kff * measured / max_speed * 100). Once the
      wheel turns (|measured| >= breakaway_speed) the duty is held within
      max_excess of that; below it the full duty stays available to break the
      static friction. On the ground the wheels stuck until ~55-60 % and then
      pulled away with ~45 % more than rolling needed, lifting the front
      (2026-12-12). When the limit bites, the integral is recomputed to match the
      limited duty (back-calculation), so it cannot push again afterwards.
      0 = no limit. The caller passes limit_torque=False when the push cannot lift
      the front: turning on the spot (the two reaction torques cancel; the treaded
      tyres need full torque to skid, at 40 % the robot turned at 0.2 of 1 rad/s)
      and reversing (the reaction presses the front down).
    """

    def __init__(self, kp: float, ki: float, kff: float, max_speed: float,
                 min_duty: float = 0.0, max_duty: float = 100.0, i_limit: float = 30.0,
                 max_excess: float = 0.0, breakaway_speed: float = 0.03):
        if max_speed <= 0.0:
            raise ValueError('max_wheel_speed must be positive')
        self.kp = kp
        self.ki = ki
        self.kff = kff
        self.max_speed = max_speed
        self.min_duty = min_duty
        self.max_duty = max_duty
        self.i_limit = i_limit
        self.max_excess = max_excess
        self.breakaway_speed = breakaway_speed
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, target: float, measured: float, dt: float,
               limit_torque: bool = True) -> float:
        if abs(target) < 1e-4:
            self.reset()
            return 0.0
        if self.integral != 0.0 and math.copysign(1.0, self.integral) != math.copysign(1.0, target):
            # Direction changed: don't let the integral built up in the old
            # direction brake the new one.
            self.reset()

        error = target - measured
        feedforward = self.kff * target / self.max_speed * 100.0
        unclamped = feedforward + self.kp * error + self.ki * (self.integral + error * dt)
        saturated = abs(unclamped) >= self.max_duty
        if not saturated or math.copysign(1.0, error) != math.copysign(1.0, unclamped):
            self.integral += error * dt
        if self.ki > 0.0:
            bound = self.i_limit / self.ki
            self.integral = max(-bound, min(bound, self.integral))

        duty = feedforward + self.kp * error + self.ki * self.integral
        duty = max(-self.max_duty, min(self.max_duty, duty))
        limited = self._limit_torque(duty, target, measured) if limit_torque else duty
        if limited != duty:
            duty = limited
            if self.ki > 0.0:
                self.integral = (duty - feedforward - self.kp * error) / self.ki
        if duty * target > 0.0 and abs(duty) < self.min_duty:
            duty = math.copysign(self.min_duty, duty)
        elif duty * target <= 0.0:
            # If the PI wants to brake, let the motor coast; driving the
            # H-bridge in reverse makes the wheel judder.
            duty = 0.0
        return duty

    def _limit_torque(self, duty: float, target: float, measured: float) -> float:
        if self.max_excess <= 0.0 or abs(measured) < self.breakaway_speed:
            return duty
        if measured * target <= 0.0:
            return duty           # turning against its own motion: leave it to the PI
        back_emf = self.kff * measured / self.max_speed * 100.0
        if target > 0.0:
            return min(duty, back_emf + self.max_excess)
        return max(duty, back_emf - self.max_excess)


class LowPassFilter:

    def __init__(self, alpha: float):
        self.alpha = max(0.0, min(1.0, alpha))
        self.value = 0.0

    def step(self, sample: float) -> float:
        self.value += self.alpha * (sample - self.value)
        return self.value
