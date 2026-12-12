"""robot_pose_node: what the browser shows, at the rate it shows it.

/ugv/robot_pose (PoseStamped): in the map frame if map -> base_link exists
(SLAM running), otherwise in the odom frame (the browser cannot read TF).
/ugv/ui/speed (Twist): twist of the latest /wheel/odom.
/ugv/ui/line (LineState): the latest /line/state, unchanged.

The last two exist for rosbridge: /wheel/odom and /line/state run at 50 Hz and
rosbridge wakes up for every message even when the browser throttles it, which
cost a full Cortex-A53 core. Both are relayed at `rate`, and only when a new
message arrived. They are taken serialized, so the line state is never decoded here.
"""

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener
from ugv_hal.executor import spin
from ugv_interfaces.msg import LineState


class RobotPoseNode(Node):

    def __init__(self):
        super().__init__('robot_pose_node')
        self.declare_parameter('frames', ['map', 'odom'])
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate', 10.0)
        self.frames = list(self.get_parameter('frames').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PoseStamped, 'ugv/robot_pose', 10)
        self.speed_pub = self.create_publisher(Twist, 'ugv/ui/speed', 10)
        self.line_pub = self.create_publisher(LineState, 'ugv/ui/line', 10)
        self.odom = None      # latest serialized /wheel/odom not yet relayed
        self.line = None      # latest serialized /line/state not yet relayed
        self.create_subscription(Odometry, 'wheel/odom', self._on_odom, 1, raw=True)
        self.create_subscription(LineState, 'line/state', self._on_line, 1, raw=True)
        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)

    def _on_odom(self, data):
        self.odom = data

    def _on_line(self, data):
        self.line = data

    def _tick(self):
        self._relay()
        self._publish_pose()

    def _relay(self):
        if self.odom is not None:
            odom = deserialize_message(self.odom, Odometry)
            self.odom = None
            self.speed_pub.publish(odom.twist.twist)
        if self.line is not None:
            self.line_pub.publish(self.line)
            self.line = None

    def _publish_pose(self):
        for frame in self.frames:
            try:
                tf = self.buffer.lookup_transform(frame, self.base_frame, Time())
            except TransformException:
                continue
            msg = PoseStamped()
            msg.header = tf.header
            msg.pose.position.x = tf.transform.translation.x
            msg.pose.position.y = tf.transform.translation.y
            msg.pose.orientation = tf.transform.rotation
            self.pub.publish(msg)
            return


def main(args=None):
    rclpy.init(args=args)
    node = RobotPoseNode()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
