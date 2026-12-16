import math

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef("TURTLEBOT")
        if self.robot is None:
            raise RuntimeError("DEF TURTLEBOT is missing")
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("ground_truth")
        self.clock = self.node.create_publisher(Clock, "/clock", 10)
        self.pose = self.node.create_publisher(PoseStamped, "/ground_truth", 20)
        self.contacts = self.node.create_publisher(PolygonStamped, "/contacts", 20)

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock.publish(Clock(clock=stamp))

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        position = self.robot.getPosition()
        matrix = self.robot.getOrientation()
        yaw = math.atan2(matrix[3], matrix[0])
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pose.publish(pose)

        # The arena floor is z=0. Include the wheels and all other child solids.
        contacts = PolygonStamped()
        contacts.header = pose.header
        for contact in self.robot.getContactPoints(includeDescendants=True):
            x, y, z = contact.point
            if z > 0.001:
                contacts.polygon.points.append(Point32(x=x, y=y, z=z))
        self.contacts.publish(contacts)
