#!/usr/bin/env python3

from copy import deepcopy
from typing import Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener


def _prepare_goal(
    goal: PoseStamped,
    map_frame: str,
    stamp: TimeMsg,
    transform: Optional[TransformStamped] = None,
) -> PoseStamped:
    """Transform a copied goal into map and request the latest TF time."""
    stamped_goal = deepcopy(goal)
    if stamped_goal.header.frame_id != map_frame:
        if transform is None:
            raise ValueError("A transform is required for a non-map goal")
        if (
            transform.header.frame_id != map_frame
            or transform.child_frame_id != stamped_goal.header.frame_id
        ):
            raise ValueError(
                "Goal transform frames do not match the requested frames"
            )
        stamped_goal.pose = do_transform_pose(stamped_goal.pose, transform)
        stamped_goal.header.frame_id = map_frame
    stamped_goal.header.stamp = stamp
    return stamped_goal


class Nav2GlobalPathBridge(Node):
    """Request a map-frame path from Nav2 for each new PoseStamped goal."""

    def __init__(self) -> None:
        super().__init__("nav2_global_path_bridge")

        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("path_topic", "/plan")
        self.declare_parameter("compute_path_action", "/compute_path_to_pose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("enabled_topic", "/neupan/enabled")
        self.declare_parameter("auto_enable_after_path", True)
        self.declare_parameter(
            "disable_other_sources_on_auto_enable", True
        )
        self.declare_parameter(
            "dock_enabled_topic", "/charge_dock/enabled"
        )
        self.declare_parameter(
            "follow_enabled_topic", "/human_follower/enabled"
        )
        self.declare_parameter(
            "nav2_follow_enabled_topic", "/nav2_human_follower/enabled"
        )

        goal_topic = str(self.get_parameter("goal_topic").value)
        path_topic = str(self.get_parameter("path_topic").value)
        action_name = str(self.get_parameter("compute_path_action").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.planner_id = str(self.get_parameter("planner_id").value)
        enabled_topic = str(self.get_parameter("enabled_topic").value)
        self._auto_enable_after_path = bool(
            self.get_parameter("auto_enable_after_path").value
        )
        self._disable_other_sources_on_auto_enable = bool(
            self.get_parameter("disable_other_sources_on_auto_enable").value
        )
        self._dock_enabled_topic = str(
            self.get_parameter("dock_enabled_topic").value
        )
        self._follow_enabled_topic = str(
            self.get_parameter("follow_enabled_topic").value
        )
        self._nav2_follow_enabled_topic = str(
            self.get_parameter("nav2_follow_enabled_topic").value
        )

        self._client = ActionClient(self, ComputePathToPose, action_name)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._path_pub = self.create_publisher(Path, path_topic, 10)
        self._enabled_pub = self.create_publisher(
            Bool,
            enabled_topic,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self._goal_sub = self.create_subscription(
            PoseStamped, goal_topic, self._on_goal, 10
        )

        latched_bool_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._other_enabled_pubs = {
            self._dock_enabled_topic: self.create_publisher(
                Bool, self._dock_enabled_topic, latched_bool_qos
            ),
            self._follow_enabled_topic: self.create_publisher(
                Bool, self._follow_enabled_topic, latched_bool_qos
            ),
            self._nav2_follow_enabled_topic: self.create_publisher(
                Bool, self._nav2_follow_enabled_topic, latched_bool_qos
            ),
        }

        self._generation = 0
        self._pending_goal: Optional[Tuple[int, PoseStamped]] = None
        self._active_goal_handle = None
        self._server_wait_warned = False
        self._tf_wait_warned = False
        self.create_timer(0.1, self._send_pending_goal)
        self._set_enabled(False)

        self.get_logger().info(
            f"Nav2 path bridge ready: {goal_topic} -> {action_name} "
            f"-> {path_topic}; auto_enable_after_path="
            f"{self._auto_enable_after_path}"
        )

    def _on_goal(self, goal: PoseStamped) -> None:
        self._set_enabled(False)
        if not goal.header.frame_id:
            self.get_logger().error(
                "Goal frame_id is empty; cannot transform goal into "
                f"'{self.map_frame}'"
            )
            return

        self._generation += 1
        self._pending_goal = (self._generation, goal)
        self._server_wait_warned = False
        self._tf_wait_warned = False

        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None

        self._send_pending_goal()

    def _send_pending_goal(self) -> None:
        if self._pending_goal is None or not self._client.server_is_ready():
            if self._pending_goal is not None and not self._server_wait_warned:
                self.get_logger().warning(
                    "Waiting for Nav2 ComputePathToPose action server"
                )
                self._server_wait_warned = True
            return

        generation, goal = self._pending_goal
        transform = None
        if goal.header.frame_id != self.map_frame:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self.map_frame,
                    goal.header.frame_id,
                    Time(),
                    timeout=Duration(seconds=0.1),
                )
            except TransformException as exc:
                if not self._tf_wait_warned:
                    self.get_logger().warning(
                        "Waiting to transform goal from "
                        f"'{goal.header.frame_id}' to '{self.map_frame}': "
                        f"{exc}"
                    )
                    self._tf_wait_warned = True
                return

        input_frame = goal.header.frame_id
        input_stamp = goal.header.stamp
        try:
            goal = _prepare_goal(
                goal,
                self.map_frame,
                TimeMsg(),
                transform,
            )
        except ValueError as exc:
            self._pending_goal = None
            self.get_logger().error(f"Cannot prepare goal for Nav2: {exc}")
            return

        self._pending_goal = None
        self.get_logger().info(
            f"Prepared goal for Nav2: {input_frame} -> "
            f"{goal.header.frame_id}; input stamp "
            f"{input_stamp.sec}.{input_stamp.nanosec:09d}, "
            "using latest TF"
        )

        request = ComputePathToPose.Goal()
        request.goal = goal
        request.planner_id = self.planner_id
        request.use_start = False

        future = self._client.send_goal_async(request)
        future.add_done_callback(
            lambda completed: self._on_goal_response(completed, generation)
        )

    def _on_goal_response(self, future, generation: int) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if generation == self._generation:
                self.get_logger().error(f"Nav2 path request failed: {exc}")
            return

        if generation != self._generation:
            if goal_handle is not None and goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Nav2 rejected the global path request")
            return

        self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda completed: self._on_result(completed, generation)
        )

    def _on_result(self, future, generation: int) -> None:
        try:
            wrapped_result = future.result()
        except Exception as exc:
            if generation == self._generation:
                self.get_logger().error(f"Nav2 path result failed: {exc}")
            return

        if generation != self._generation:
            return

        self._active_goal_handle = None
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f"Nav2 path planning ended with status {wrapped_result.status}"
            )
            return

        path = wrapped_result.result.path
        if path.header.frame_id != self.map_frame:
            self.get_logger().error(
                f"Planner returned path frame '{path.header.frame_id}', "
                f"expected '{self.map_frame}'"
            )
            return
        if not path.poses:
            self.get_logger().error("Nav2 returned an empty global path")
            return

        self._path_pub.publish(path)
        self.get_logger().info(
            f"Published Nav2 global path with {len(path.poses)} poses"
        )
        if self._auto_enable_after_path:
            if self._disable_other_sources_on_auto_enable:
                for topic, publisher in self._other_enabled_pubs.items():
                    self._publish_bool(publisher, False)
                self.get_logger().info(
                    "Disabled dock/follow/nav2_follow sources before "
                    "auto-enabling NeuPAN"
                )
            self._set_enabled(True)
            self.get_logger().info(
                "NeuPAN enabled automatically after successful global path"
            )

    def _set_enabled(self, enabled: bool) -> None:
        self._publish_bool(self._enabled_pub, enabled)

    @staticmethod
    def _publish_bool(publisher, enabled: bool) -> None:
        message = Bool()
        message.data = enabled
        publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Nav2GlobalPathBridge()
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
