import csv
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped, PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from nav_practice.route import GOALS, RADIUS, TIME_LIMIT


def goal_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


class Experiment(Node):
    def __init__(self):
        super().__init__("experiment")
        folder = self.declare_parameter("output", "auto").value
        if folder == "auto":
            folder = time.strftime("demo/%Y%m%d-%H%M%S")
        self.output = Path(folder)
        self.output.mkdir(parents=True, exist_ok=False)
        self.client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.state = self.create_client(GetState, "/bt_navigator/get_state")
        self.localized = False
        self.positions = {}
        self.contacts = {}
        self.create_subscription(PoseStamped, "/ground_truth", self.read_pose, 100)
        self.create_subscription(PolygonStamped, "/contacts", self.read_contacts, 100)
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self.read_amcl,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def read_amcl(self, message):
        self.localized = True

    def read_pose(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        point = message.pose.position
        self.positions[stamp] = (point.x, point.y)

    def read_contacts(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        self.contacts[stamp] = len(message.polygon.points)

    def now(self):
        return self.get_clock().now().nanoseconds

    def wait_ready(self):
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if not (
                self.localized
                and self.positions
                and self.contacts
                and self.client.server_is_ready()
            ):
                continue
            if self.state.service_is_ready():
                reply = self.state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, reply, timeout_sec=1.0)
                if (
                    reply.done()
                    and reply.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                ):
                    return
            time.sleep(0.1)
        raise TimeoutError("Nav2, AMCL or the supervisor did not start in 90 s")

    def run(self):
        self.wait_ready()
        delay = self.declare_parameter("delay", 0).value
        if delay > 0:
            self.get_logger().info(f"Starting in {delay} seconds")
            deadline = time.monotonic() + delay
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
        goal = NavigateThroughPoses.Goal()
        goal.poses = [goal_pose(*point) for point in GOALS]
        self.get_logger().info(f"Sending {len(GOALS)} poses to Nav2")
        start = self.now()
        request = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, request, timeout_sec=10)
        if not request.done() or not request.result().accepted:
            raise RuntimeError("Nav2 did not accept the route")

        handle = request.result()
        result = handle.get_result_async()
        deadline = time.monotonic() + 300
        while not result.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.now() - start) * 1e-9 > TIME_LIMIT or time.monotonic() > deadline:
                break
        end = self.now()
        if result.done():
            status = result.result().status
            message = result.result().result.error_msg
        else:
            status = GoalStatus.STATUS_UNKNOWN
            message = "Timeout"
            rclpy.spin_until_future_complete(
                self, handle.cancel_goal_async(), timeout_sec=2
            )

        # Drain the final supervisor sample for the action result timestamp.
        deadline = time.monotonic() + 2
        while (
            end not in self.positions or end not in self.contacts
        ) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.save(start, end, status, message)

    def save(self, start, end, status, message):
        times = [None] * len(GOALS)
        current = 0
        stamps = sorted(t for t in self.positions if start <= t <= end)
        collisions = sum(n > 0 for t, n in self.contacts.items() if start <= t <= end)
        with (self.output / "track.csv").open("w", newline="") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow(["time_s", "x_m", "y_m", "contacts"])
            for stamp in stamps:
                x, y = self.positions[stamp]
                elapsed = round((stamp - start) * 1e-9, 6)
                writer.writerow(
                    [elapsed, round(x, 6), round(y, 6), self.contacts.get(stamp)]
                )
                if (
                    current < len(GOALS)
                    and math.dist((x, y), GOALS[current][:2]) <= RADIUS
                ):
                    times[current] = elapsed
                    current += 1

        duration = round((end - start) * 1e-9, 6)
        final_distance = (
            math.dist(self.positions[end], GOALS[-1][:2])
            if end in self.positions
            else None
        )
        # Webots advances the scene by 32 ms on every step.
        complete = (
            start in self.positions
            and end in self.positions
            and all(t in self.contacts for t in stamps)
            and all(abs(b - a - 32_000_000) <= 1 for a, b in zip(stamps, stamps[1:]))
        )
        success = (
            complete
            and current == len(GOALS)
            and status == GoalStatus.STATUS_SUCCEEDED
            and final_distance <= RADIUS
            and collisions == 0
            and duration <= TIME_LIMIT
        )
        summary = {
            "success": success,
            "action_status": status,
            "message": message,
            "start_s": round(start * 1e-9, 6),
            "duration_s": duration,
            "arrival_s": times,
            "contact_steps": collisions,
            "final_distance_m": final_distance,
            "complete": complete,
            "radius_m": RADIUS,
            "limit_s": TIME_LIMIT,
            "goals": GOALS,
        }
        (self.output / "result.json").write_text(json.dumps(summary, indent=2) + "\n")
        self.get_logger().info(
            f"Passed {current}/{len(GOALS)} goals in {duration:.2f} s, contact steps: {collisions}, success: {success}"
        )
        return success


def main():
    rclpy.init()
    node = Experiment()
    try:
        if not node.run():
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
