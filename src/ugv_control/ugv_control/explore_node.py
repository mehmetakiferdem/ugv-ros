"""explore_node: autonomous mode ('auto'), drives around without hitting obstacles.

Inputs  : /scan, odom_topic (speed, for the stuck check), /ugv/mode (latched)
Outputs : /cmd_vel/auto (only while the mode is 'auto'),
          /ugv/auto/status (latched String: cruise | backup: ... | rotate: ... | stuck: ...)
The logic is in ugv_control/explore.py. mode_manager_node's lidar brake stays active
in auto mode as a second layer. Re-selecting the mode resets a 'stuck' robot.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ugv_control.explore import ExploreConfig, Explorer
from ugv_control.safety import Footprint, LidarPose
from ugv_hal.executor import spin

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ExploreNode(Node):

    def __init__(self):
        super().__init__('explore_node')
        defaults = ExploreConfig()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('odom_topic', '/wheel/odom')
        self.declare_parameter('footprint.front', 0.17)
        self.declare_parameter('footprint.rear', 0.09)
        self.declare_parameter('footprint.half_width', 0.09)
        self.declare_parameter('lidar.x', 0.0)
        self.declare_parameter('lidar.y', 0.0)
        self.declare_parameter('lidar.yaw', 0.0)
        p = lambda name: self.get_parameter(name).value  # noqa: E731

        config = ExploreConfig(**{name: type(value)(p(name))
                                  for name, value in vars(defaults).items()})
        body = Footprint(p('footprint.front'), p('footprint.rear'), p('footprint.half_width'))
        lidar = LidarPose(p('lidar.x'), p('lidar.y'), p('lidar.yaw'))
        self.explorer = Explorer(config, body, lidar)
        self.scan_timeout = p('scan_timeout')
        self.scan_time = None
        self.scan = None          # latest scan, processed only in auto mode
        self.speed = 0.0
        self.active = False
        self.last_status = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel/auto', 10)
        self.status_pub = self.create_publisher(String, 'ugv/auto/status', LATCHED)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic'), self._on_odom, 10)
        self.create_subscription(String, 'ugv/mode', self._on_mode, LATCHED)
        self.create_timer(1.0 / p('rate'), self._tick)
        self._set_status('idle')

    def _on_scan(self, msg: LaserScan):
        # Only kept here: the clearances are computed in _tick, and only in auto mode
        # (computing them for every scan cost ~17 % CPU with the mode off).
        self.scan = msg
        self.scan_time = time.monotonic()

    def _on_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x

    def _on_mode(self, msg: String):
        active = msg.data == 'auto'
        if active and not self.active:
            self.explorer.reset()
            self.get_logger().info('auto: started')
        if not active and self.active:
            self.cmd_pub.publish(Twist())
            self._set_status('idle')
        self.active = active

    def _set_status(self, status):
        if status != self.last_status:
            self.last_status = status
            self.status_pub.publish(String(data=status))
            if status not in ('idle', 'cruise'):
                self.get_logger().warn(f'auto: {status}')

    def _tick(self):
        if not self.active:
            return
        now = time.monotonic()
        cmd = Twist()
        if self.scan_time is None or now - self.scan_time > self.scan_timeout:
            self._set_status('waiting for the lidar')
        else:
            if self.scan is not None:
                s, self.scan = self.scan, None
                self.explorer.set_scan(s.ranges, s.angle_min, s.angle_increment,
                                       s.range_min, s.range_max)
            cmd.linear.x, cmd.angular.z = self.explorer.step(now, self.speed)
            self._set_status(self.explorer.status())
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ExploreNode()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
