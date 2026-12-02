import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

LINEAR_SPEED = 0.2
ANGULAR_SPEED = 0.1
LAPS = 4
RECORDER_NAME = "practice_05_bag"


class CircleMotion(Node):
    def __init__(self):
        super().__init__("circle_motion")
        self.angle = None
        self.turned = 0.0
        self.laps = 0
        self.ready_at = None
        self.started = False
        self.stopped_at = None
        self.map_time = None
        self.done = False

        self.velocity = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(TFMessage, "/tf", self.read_pose, 100)
        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.read_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(0.1, self.drive)
        self.get_logger().info("Waiting for the controller, the first map and the bag.")

    def read_map(self, message):
        self.map_time = Time.from_msg(message.header.stamp).nanoseconds

    def read_pose(self, message):
        for pose in message.transforms:
            if (pose.header.frame_id, pose.child_frame_id) == ("world", "base_link_gt"):
                position = pose.transform.translation
                angle = math.atan2(position.y, position.x)
                if self.started and self.stopped_at is None:
                    self.turned += math.remainder(angle - self.angle, math.tau)
                self.angle = angle
                break

    def recorder_ready(self):
        return all(
            any(
                subscription.node_name == RECORDER_NAME
                for subscription in self.get_subscriptions_info_by_topic(topic)
            )
            for topic in ("/map", "/tf")
        )

    def drive(self):
        now = self.get_clock().now()
        if not self.started:
            if self.ready_at is None:
                if (
                    self.angle is not None
                    and self.map_time is not None
                    and self.velocity.get_subscription_count()
                    and self.recorder_ready()
                ):
                    self.ready_at = now
                return
            if (now - self.ready_at).nanoseconds < 1_000_000_000:
                return
            self.started = True
            self.get_logger().info("Recording four laps.")

        command = TwistStamped()
        command.header.stamp = now.to_msg()
        command.header.frame_id = "base_link"
        lap = int(self.turned / math.tau)
        if lap > self.laps:
            self.laps = lap
            self.get_logger().info(f"Lap {lap}/{LAPS} complete.")

        if lap < LAPS:
            command.twist.linear.x = LINEAR_SPEED
            command.twist.angular.z = ANGULAR_SPEED
        elif self.stopped_at is None:
            self.stopped_at = now.nanoseconds
        self.velocity.publish(command)

        if self.stopped_at is not None and self.map_time > self.stopped_at:
            self.get_logger().info("Final map received. Closing the bag.")
            self.done = True


def main():
    rclpy.init()
    node = CircleMotion()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
