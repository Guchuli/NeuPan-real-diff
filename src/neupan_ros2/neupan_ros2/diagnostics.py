"""Optional offline diagnostics for NeuPAN heading/cross-track debugging.

This module is intentionally kept separate from the main control flow.
It is enabled only when NEUPAN_DIAGNOSTICS=1.
"""

import csv
import math
import os
import time

import numpy as np

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class DiagnosticsRecorder:
    """Record raw/commanded omega, reference yaw and cross-track error.

    The recorder is a no-op unless the environment variable
    NEUPAN_DIAGNOSTICS is set to 1/true/yes/on.
    """

    def __init__(self, node) -> None:
        self.enabled = os.environ.get(
            'NEUPAN_DIAGNOSTICS', '0'
        ).strip().lower() in ('1', 'true', 'yes', 'on')
        if not self.enabled:
            return

        self.node = node
        self.path = os.environ.get(
            'NEUPAN_DIAGNOSTICS_PATH', '/tmp/neupan_yaw_diag.csv'
        )
        odom_topic = os.environ.get('NEUPAN_DIAG_ODOM_TOPIC', '/odom')
        arbiter_topic = os.environ.get(
            'NEUPAN_DIAG_ARBITER_CMD_TOPIC', '/cmd_vel_raw'
        )
        chassis_topic = os.environ.get(
            'NEUPAN_DIAG_CHASSIS_CMD_TOPIC', '/cmd_vel'
        )

        bool_topics = {
            'neupan_enabled': (
                'NEUPAN_DIAG_ENABLED_TOPIC', '/neupan/enabled'
            ),
            'dock_enabled': (
                'NEUPAN_DIAG_DOCK_ENABLED_TOPIC', '/charge_dock/enabled'
            ),
            'follow_enabled': (
                'NEUPAN_DIAG_FOLLOW_ENABLED_TOPIC', '/human_follower/enabled'
            ),
            'nav2_follow_enabled': (
                'NEUPAN_DIAG_NAV2_FOLLOW_ENABLED_TOPIC',
                '/nav2_human_follower/enabled',
            ),
            'manual_override': (
                'NEUPAN_DIAG_MANUAL_OVERRIDE_TOPIC',
                '/human_follower/manual_override',
            ),
        }
        self._bool_flags = {name: None for name in bool_topics}

        self._last_path_update = None
        self._odom_omega = float('nan')
        self._arbiter_linear = float('nan')
        self._arbiter_angular = float('nan')
        self._chassis_linear = float('nan')
        self._chassis_angular = float('nan')
        self._file = open(self.path, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._writer.writerow([
            'time',
            'point_index',
            'yaw_ref',
            'yaw_actual',
            'yaw_error',
            'cross_track_error',
            'dist_to_cur_point',
            'v_raw',
            'omega_raw',
            'omega_cmd',
            'neupan_enabled',
            'dock_enabled',
            'follow_enabled',
            'nav2_follow_enabled',
            'manual_override',
            'cmd_arbiter_linear',
            'cmd_arbiter_angular',
            'cmd_chassis_linear',
            'cmd_chassis_angular',
            'omega_odom',
            'linear_cmd',
            'stop',
            'arrive',
            'min_distance',
            'min_obs_dist_geom',
            'nearest_obs_local_x',
            'nearest_obs_local_y',
            'obstacle_count',
            'path_update_age',
            'solve_time',
        ])

        self._odom_sub = self.node.create_subscription(
            Odometry,
            odom_topic,
            self._on_odom,
            10,
        )
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._bool_subs = [
            self.node.create_subscription(
                Bool,
                os.environ.get(env_name, default_topic),
                lambda message, flag=name: self._on_bool(flag, message),
                latched_qos,
            )
            for name, (env_name, default_topic) in bool_topics.items()
        ]
        self._arbiter_sub = self.node.create_subscription(
            Twist,
            arbiter_topic,
            self._on_arbiter_cmd,
            10,
        )
        self._chassis_sub = self.node.create_subscription(
            Twist,
            chassis_topic,
            self._on_chassis_cmd,
            10,
        )
        self.node.get_logger().info(
            f'NeuPAN diagnostics enabled: {self.path}'
        )

    def _on_odom(self, message: Odometry) -> None:
        self._odom_omega = float(message.twist.twist.angular.z)

    def _on_bool(self, flag: str, message: Bool) -> None:
        self._bool_flags[flag] = bool(message.data)

    def _on_arbiter_cmd(self, message: Twist) -> None:
        self._arbiter_linear = float(message.linear.x)
        self._arbiter_angular = float(message.angular.z)

    def _on_chassis_cmd(self, message: Twist) -> None:
        self._chassis_linear = float(message.linear.x)
        self._chassis_angular = float(message.angular.z)

    def on_path_update(self) -> None:
        if not self.enabled:
            return
        self._last_path_update = time.monotonic()

    @staticmethod
    def _geometric_obs_distance(robot_state, obstacle_points, planner):
        """True geometric distance from robot footprint to nearest obstacle.

        Both robot_state and obstacle_points are in the map frame. Points are
        transformed into the robot frame, then the distance to the footprint
        polygon is computed via the same G/h half-plane form DUNE uses.
        Returns (min_distance, nearest_point_x, nearest_point_y).
        """
        if robot_state is None or obstacle_points is None:
            return float('nan'), float('nan'), float('nan')

        points = np.asarray(obstacle_points, dtype=float)
        if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] == 0:
            return float('nan'), float('nan'), float('nan')

        x = float(robot_state[0, 0])
        y = float(robot_state[1, 0])
        theta = float(robot_state[2, 0])
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        rot = np.array([[cos_t, -sin_t], [sin_t, cos_t]])
        local = rot.T @ (points[:2, :] - np.array([[x], [y]]))

        vertices = np.asarray(getattr(planner.robot, 'vertices', []), dtype=float)
        if vertices.ndim == 2 and vertices.shape[0] == 2 and vertices.shape[1] >= 3:
            edge = np.roll(vertices, -1, axis=1) - vertices
            a = edge[1, :]
            b = -edge[0, :]
            c = a * vertices[0, :] + b * vertices[1, :]
            norm = np.hypot(a, b)
            signed = (a[:, None] * local[0, :] + b[:, None] * local[1, :] - c[:, None]) / norm[:, None]
            # Distance to convex polygon: max of violated half-planes, clipped at 0.
            poly_dist = np.max(signed, axis=0)
            poly_dist = np.maximum(poly_dist, 0.0)
        else:
            radii = np.hypot(local[0, :], local[1, :])
            poly_dist = radii - 0.225

        nearest_idx = int(np.argmin(poly_dist))
        return (
            float(poly_dist[nearest_idx]),
            float(local[0, nearest_idx]),
            float(local[1, nearest_idx]),
        )

    def record(
        self,
        action,
        info,
        vel_msg,
        robot_state,
        planner,
        obstacle_count: int = 0,
        obstacle_points=None,
    ) -> None:
        if not self.enabled:
            return

        now = time.monotonic()
        ref_states = info.get('ref_state_list') if info else None
        yaw_ref = (
            float(ref_states[0][2, 0])
            if ref_states and len(ref_states) > 0
            else float('nan')
        )
        yaw_actual = (
            float(robot_state[2, 0])
            if robot_state is not None
            else float('nan')
        )
        yaw_error = (
            math.atan2(math.sin(yaw_ref - yaw_actual),
                       math.cos(yaw_ref - yaw_actual))
            if math.isfinite(yaw_ref) and math.isfinite(yaw_actual)
            else float('nan')
        )

        point_index = int(planner.ipath.point_index)
        cur_point = planner.ipath.cur_point
        if robot_state is not None and cur_point is not None:
            dx = float(robot_state[0, 0] - cur_point[0, 0])
            dy = float(robot_state[1, 0] - cur_point[1, 0])
            theta = float(cur_point[2, 0])
            cross_track_error = -dx * math.sin(theta) + dy * math.cos(theta)
            dist_to_cur_point = math.hypot(dx, dy)
        else:
            cross_track_error = float('nan')
            dist_to_cur_point = float('nan')

        action_valid = (
            action is not None and len(action.shape) == 2
            and action.shape[0] > 1 and action.shape[1] > 0
        )
        v_raw = float(action[0, 0]) if action_valid else float('nan')
        omega_raw = float(action[1, 0]) if action_valid else float('nan')
        omega_cmd = float(vel_msg.angular.z)
        linear_cmd = float(vel_msg.linear.x)
        min_distance = getattr(planner, 'min_distance', float('nan'))
        geom_dist, nearest_x, nearest_y = self._geometric_obs_distance(
            robot_state, obstacle_points, planner
        )
        path_update_age = (
            now - self._last_path_update
            if self._last_path_update is not None
            else float('nan')
        )
        solve_time = (
            float(info.get('solve_time'))
            if info and 'solve_time' in info
            else float('nan')
        )

        self._writer.writerow([
            f'{now:.6f}',
            point_index,
            f'{yaw_ref:.6f}',
            f'{yaw_actual:.6f}',
            f'{yaw_error:.6f}',
            f'{cross_track_error:.6f}',
            f'{dist_to_cur_point:.6f}',
            f'{v_raw:.6f}',
            f'{omega_raw:.6f}',
            f'{omega_cmd:.6f}',
            *[
                '' if self._bool_flags[name] is None
                else int(self._bool_flags[name])
                for name in (
                    'neupan_enabled',
                    'dock_enabled',
                    'follow_enabled',
                    'nav2_follow_enabled',
                    'manual_override',
                )
            ],
            f'{self._arbiter_linear:.6f}',
            f'{self._arbiter_angular:.6f}',
            f'{self._chassis_linear:.6f}',
            f'{self._chassis_angular:.6f}',
            f'{self._odom_omega:.6f}',
            f'{linear_cmd:.6f}',
            int(bool(info and info.get('stop'))),
            int(bool(info and info.get('arrive'))),
            f'{min_distance:.6f}' if math.isfinite(min_distance) else 'inf',
            f'{geom_dist:.6f}' if math.isfinite(geom_dist) else 'inf',
            f'{nearest_x:.6f}' if math.isfinite(nearest_x) else 'inf',
            f'{nearest_y:.6f}' if math.isfinite(nearest_y) else 'inf',
            int(obstacle_count),
            f'{path_update_age:.6f}',
            f'{solve_time:.6f}',
        ])
        self._file.flush()
