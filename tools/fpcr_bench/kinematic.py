"""cmd_vel을 적분해 odom과 TF(map → odom → base_footprint)를 내는 운동학 노드.

~/bench_reset(Trigger)으로 시작 자세(0, 0, 0)로 되돌린다. 이름공간 안에서 띄운다.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

# ---- 주기와 명령 끊김 ----
RATE_HZ = 50.0
CMD_TIMEOUT_S = 0.3


class Kinematic(Node):
    def __init__(self):
        super().__init__("bench_kinematic")
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.cmd_at = None
        self.last = None
        self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.tf_pub = self.create_publisher(TFMessage, "tf", 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub = self.create_publisher(TFMessage, "tf_static", latched)
        self.create_service(Trigger, "bench_reset", self._on_reset)
        self.create_timer(1.0 / RATE_HZ, self._step)
        self._publish_static()

    def _now(self):
        return self.get_clock().now()

    def _publish_static(self):
        t = TransformStamped()
        t.header.stamp = self._now().to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.rotation.w = 1.0
        self.static_pub.publish(TFMessage(transforms=[t]))

    def _on_cmd(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.cmd_at = self._now()

    def _on_reset(self, _req, resp):
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.cmd_at = None
        resp.success = True
        return resp

    def _step(self):
        now = self._now()
        dt = 0.0 if self.last is None else (now - self.last).nanoseconds * 1e-9
        self.last = now
        if self.cmd_at is None or (now - self.cmd_at).nanoseconds * 1e-9 > CMD_TIMEOUT_S:
            self.v = self.w = 0.0
        # 가운데 각으로 적분
        mid = self.yaw + 0.5 * self.w * dt
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        stamp = now.to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf_pub.publish(TFMessage(transforms=[t]))


def main():
    rclpy.init()
    node = Kinematic()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
