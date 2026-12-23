#!/usr/bin/env python3
"""Watchdog that triggers a global replan when NeuPAN stalls.

NeuPAN is a local MPC (~1 m horizon). If the Nav2 global path is not
traversable (e.g. sparse map) and the dense local obstacles cannot be
cleared within the horizon, the robot stops in place and never asks for
a new global path. This node detects that stall and republishes the last
goal to /goal_pose, which makes nav2_global_path_bridge request a fresh
/compute_path_to_pose and publish a new /plan. With
refresh_initial_path=true, neupan_node adopts the new path and resets.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class StallReplanWatchdog(Node):
    def __init__(self) -> None:
        super().__init__("stall_replan_watchdog")

        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("enabled_topic", "/neupan/enabled")
        self.declare_parameter("arrive_topic", "/neupan/arrive")
        self.declare_parameter("stall_timeout", 4.0)
        self.declare_parameter("progress_radius", 0.10)
        self.declare_parameter("replan_cooldown", 6.0)
        self.declare_parameter("goal_distance_threshold", 0.55)
        self.declare_parameter("max_replans", 4)
        self.declare_parameter("enabled", True)

        goal_topic = str(self.get_parameter("goal_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        enabled_topic = str(self.get_parameter("enabled_topic").value)
        arrive_topic = str(self.get_parameter("arrive_topic").value)
        self._stall_timeout = float(self.get_parameter("stall_timeout").value)
        self._progress_radius = float(self.get_parameter("progress_radius").value)
        self._replan_cooldown = float(self.get_parameter("replan_cooldown").value)
        self._goal_distance_threshold = float(
            self.get_parameter("goal_distance_threshold").value
        )
        self._max_replans = int(self.get_parameter("max_replans").value)
        self._enabled = bool(self.get_parameter("enabled").value)

        self._last_goal: PoseStamped | None = None
        self._polar_xy: tuple[float, float] | None = None
        self._anchor_xy: tuple[float, float] | None = None
        self._last_progress_time: float | None = None
        self._last_replan_time: float = 0.0
        self._replan_count: int = 0
        self._budget_warned: bool = False
        self._arrived: bool = False

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._enabled_sub = self.create_subscription(
            Bool, enabled_topic, self._on_enabled, latched_qos
        )
        self._neupan_enabled = False
        self._arrive_sub = self.create_subscription(
            Bool, arrive_topic, self._on_arrive, latched_qos
        )

        self._goal_sub = self.create_subscription(
            PoseStamped, goal_topic, self._on_goal, 10
        )
        self._odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom, 10
        )
        self._goal_pub = self.create_publisher(PoseStamped, goal_topic, 10)

        self.create_timer(0.2, self._check_stall)
        self.get_logger().info(
            f"Stall watchdog ready: goal={goal_topic}, enabled={enabled_topic}, "
            f"stall_timeout={self._stall_timeout}s, "
            f"progress_radius={self._progress_radius}m, "
            f"replan_cooldown={self._replan_cooldown}s, "
            f"max_replans={self._max_replans}"
        )

    def _on_enabled(self, message: Bool) -> None:
        was_enabled = self._neupan_enabled
        self._neupan_enabled = bool(message.data)
        if self._neupan_enabled and not was_enabled:
            # A fresh global path / plan just became active: reset the stall
            # clock so the replan gets a fair chance to make progress.
            self._reset_progress_clock()
            self.get_logger().info("NeuPAN enabled; stall clock reset")

    def _on_arrive(self, message: Bool) -> None:
        was_arrived = self._arrived
        self._arrived = bool(message.data)
        if self._arrived and not was_arrived:
            self.get_logger().info("NeuPAN arrived; stall watchdog idle")

    def _on_goal(self, message: PoseStamped) -> None:
        # A new external goal resets the replan budget.
        if self._is_new_goal(message):
            self._replan_count = 0
            self._last_replan_time = 0.0
            self._budget_warned = False
            self._arrived = False
            self._reset_progress_clock()
            self.get_logger().info(
                "New goal observed; replan budget reset"
            )
        self._last_goal = message

    def _on_odom(self, message: Odometry) -> None:
        p = message.pose.pose.position
        self._polar_xy = (float(p.x), float(p.y))
        if self._anchor_xy is None:
            self._anchor_xy = self._polar_xy
            self._last_progress_time = time.monotonic()

    def _reset_progress_clock(self) -> None:
        now = time.monotonic()
        self._anchor_xy = self._polar_xy
        self._last_progress_time = now

    def _is_new_goal(self, message: PoseStamped) -> bool:
        if self._last_goal is None:
            return True
        a = self._last_goal.pose.position
        b = message.pose.position
        return (
            math.hypot(a.x - b.x, a.y - b.y) > 0.05
            or self._last_goal.header.frame_id != message.header.frame_id
        )

    def _near_goal(self) -> bool:
        if self._last_goal is None or self._polar_xy is None:
            return False
        g = self._last_goal.pose.position
        return (
            math.hypot(g.x - self._polar_xy[0], g.y - self._polar_xy[1])
            < self._goal_distance_threshold
        )

    def _check_stall(self) -> None:
        if not self._enabled or not self._neupan_enabled or self._arrived:
            return
        if self._last_goal is None or self._polar_xy is None:
            return
        if self._near_goal():
            return

        now = time.monotonic()
        if self._anchor_xy is None or self._last_progress_time is None:
            self._reset_progress_clock()
            return

        moved = math.hypot(
            self._polar_xy[0] - self._anchor_xy[0],
            self._polar_xy[1] - self._anchor_xy[1],
        )
        if moved >= self._progress_radius:
            self._anchor_xy = self._polar_xy
            self._last_progress_time = now
            return

        stalled_for = now - self._last_progress_time
        if stalled_for < self._stall_timeout:
            return

        if now - self._last_replan_time < self._replan_cooldown:
            return

        if self._replan_count >= self._max_replans:
            if not self._budget_warned:
                self._budget_warned = True
                self.get_logger().warn(
                    f"Stalled for {stalled_for:.1f}s but replan budget exhausted "
                    f"({self._replan_count}/{self._max_replans}); not replanning "
                    "again for this goal"
                )
            return

        self._replan_count += 1
        self._last_replan_time = now
        self._reset_progress_clock()

        republished = PoseStamped()
        republished.header = self._last_goal.header
        republished.header.stamp = self.get_clock().now().to_msg()
        republished.pose = self._last_goal.pose
        self._goal_pub.publish(republished)

        self.get_logger().warn(
            f"Stall detected for {stalled_for:.1f}s with no progress "
            f"(moved {moved:.3f}m < {self._progress_radius:.2f}m); "
            f"republishing goal for global replan "
            f"({self._replan_count}/{self._max_replans})"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StallReplanWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
