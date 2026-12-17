"""Tilt guard: keeps the front of the robot on the ground when it pulls away.

The drive wheels sit behind the caster. On the ground they stick until the duty
reaches ~55-60 %, then break free with more torque than rolling needs; the
reaction torque lifts the front (2026-12-12: a 0.4 m/s step lifted the nose and
the lidar saw the floor as an obstacle). The guard estimates how far the nose has
lifted and cuts the forward duty with a PD law:

    cut = kp * (angle - start_deg) + kd * max(nose-up rate, 0)     (angle > start_deg)

Pitch estimate (complementary filter, base_link frame, nose up = positive):
  - gyro: integrates the nose-up rate (-ω_y; ROS pitch is positive nose down)
  - accelerometer: atan2(f_x - a, f_z) pulls the integral back over fuse_tau seconds;
    a = the robot's own forward acceleration, which otherwise reads as a nose-up tilt
  - level: the resting pitch, learnt only while the robot stands still, so a tilted
    IMU mount or a sloped floor reads as 0
Without fresh IMU data the guard does nothing.
"""

import math


def rotation_rpy(roll: float, pitch: float, yaw: float):
    """3x3 rotation (IMU frame -> base_link) from roll/pitch/yaw, as in URDF/TF."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def rotate(matrix, vector):
    return [sum(matrix[i][j] * vector[j] for j in range(3)) for i in range(3)]


class TiltGuard:

    def __init__(self, start_deg: float = 6.0, kp: float = 8.0, kd: float = 0.4,
                 max_cut: float = 100.0, rate_tau: float = 0.05, fuse_tau: float = 1.0,
                 level_tau: float = 1.0, timeout: float = 0.2, mount_rpy=(0.0, 0.0, 0.0)):
        self.start = start_deg
        self.kp = kp
        self.kd = kd
        self.max_cut = max_cut
        self.rate_tau = rate_tau
        self.fuse_tau = fuse_tau
        self.level_tau = level_tau
        self.timeout = timeout
        self.mount = rotation_rpy(*mount_rpy)
        self.pitch = None        # nose-up pitch estimate [rad]
        self.level = None        # resting pitch [rad]
        self.rate = 0.0          # filtered nose-up rate [rad/s]
        self.last_time = None

    def update(self, gyro, accel, now: float, forward_accel: float = 0.0,
               stationary: bool = False):
        """One IMU sample. gyro [rad/s] and accel [m/s^2] in the IMU frame."""
        gx, gy, gz = rotate(self.mount, gyro)
        fx, fy, fz = rotate(self.mount, accel)
        accel_pitch = math.atan2(fx - forward_accel, fz)
        if self.pitch is None:
            self.pitch = self.level = accel_pitch
            self.last_time = now
            return
        dt = now - self.last_time
        self.last_time = now
        if not 0.0 < dt < 0.5:
            return
        nose_up_rate = -gy
        self.rate += dt / (self.rate_tau + dt) * (nose_up_rate - self.rate)
        self.pitch += nose_up_rate * dt
        self.pitch += dt / (self.fuse_tau + dt) * (accel_pitch - self.pitch)
        if stationary:
            self.level += dt / (self.level_tau + dt) * (self.pitch - self.level)

    def fresh(self, now: float) -> bool:
        return self.last_time is not None and now - self.last_time <= self.timeout

    def angle_deg(self) -> float:
        """How far the nose is above its resting pitch [deg]."""
        if self.pitch is None:
            return 0.0
        return math.degrees(self.pitch - self.level)

    def cut(self, now: float) -> float:
        """Duty [%] to take off the forward drive; 0 when the nose is down."""
        if not self.fresh(now):
            return 0.0
        over = self.angle_deg() - self.start
        if over <= 0.0:
            return 0.0
        cut = self.kp * over + self.kd * max(math.degrees(self.rate), 0.0)
        return min(self.max_cut, cut)


def apply_cut(duty: float, cut: float) -> float:
    """Removes `cut` from a forward duty without reversing it. Forward torque is what
    lifts the front; reverse duty and braking are left alone."""
    if cut <= 0.0 or duty <= 0.0:
        return duty
    return max(0.0, duty - cut)
