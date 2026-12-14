"""Robot Kol V3 B3: /odom mesajını odom -> rover TF dönüşümüne çevirir (RViz'de rover gezsin diye)."""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        self.yayinci = TransformBroadcaster(self)
        self.create_subscription(Odometry, "odom", self.odom_geldi, 10)

    def odom_geldi(self, msg):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = msg.header.frame_id          # "odom"
        t.child_frame_id = msg.child_frame_id            # "rover"
        p = msg.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = msg.pose.pose.orientation
        self.yayinci.sendTransform(t)


def main():
    rclpy.init()
    dugum = OdomTf()
    try:
        rclpy.spin(dugum)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass