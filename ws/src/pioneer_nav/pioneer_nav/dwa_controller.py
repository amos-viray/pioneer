#!/usr/bin/env python3
"""
Dynamic Window Approach (DWA) Local Planner for Pioneer Robot
Subscribes to: /planned_path, /odom, /scan
Publishes to:  /cmd_vel

Obstacle avoidance uses robot-local frame lidar scan directly —
no TF projection needed, works for both mapped and new obstacles.
Robot pose for path following comes from TF (map->base_link).
"""

import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from tf2_ros import Buffer, TransformListener, LookupException, \
    ConnectivityException, ExtrapolationException
import math
import numpy as np


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    while a >  math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a


class DWAController(Node):
    def __init__(self):
        super().__init__('dwa_controller')

        # ── Robot kinematic limits ──────────────────────────────────────────
        self.declare_parameter('max_linear_speed',   1.0)
        self.declare_parameter('min_linear_speed',   0.0)
        self.declare_parameter('max_angular_speed',  0.5)
        self.declare_parameter('max_linear_accel',   0.5)
        self.declare_parameter('max_angular_accel',  1.5)

        # ── Sampling resolution ─────────────────────────────────────────────
        self.declare_parameter('v_samples',   50)
        self.declare_parameter('w_samples',   51)

        # ── Simulation ──────────────────────────────────────────────────────
        self.declare_parameter('sim_time',     2.0)
        self.declare_parameter('sim_steps',    20)
        self.declare_parameter('robot_radius', 0.4)

        # ── Scoring weights ─────────────────────────────────────────────────
        self.declare_parameter('w_heading',       0.8)
        self.declare_parameter('w_clearance',     1.5)  # higher — obstacle avoidance priority
        self.declare_parameter('w_velocity',      1.0)
        self.declare_parameter('w_path_tracking', 0.5)

        # ── Goal / waypoint ─────────────────────────────────────────────────
        self.declare_parameter('goal_tolerance',     0.35)
        self.declare_parameter('waypoint_tolerance', 0.5)
        self.declare_parameter('lookahead_index',    20)

        # ── Obstacle downsampling ───────────────────────────────────────────
        self.declare_parameter('obstacle_downsample', 3)

        # ── Control frequency ───────────────────────────────────────────────
        self.declare_parameter('control_frequency', 10.0)

        self._load_params()
        self.add_on_set_parameters_callback(self._on_params_changed)

        # ── TF for robot pose only ───────────────────────────────────────────
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_frame   = 'map'
        self.base_frame  = 'base_link'

        # ── State ───────────────────────────────────────────────────────────
        self.path      = []
        self.wp_index  = 0
        self.active    = False
        self.robot_x   = 0.0
        self.robot_y   = 0.0
        self.robot_yaw = 0.0
        self.robot_v   = 0.0
        self.robot_w   = 0.0
        self.have_odom = False

        # Lidar in robot-local frame
        self.scan_ranges    = []
        self.scan_angle_min = 0.0
        self.scan_angle_inc = 0.0
        self.scan_range_max = 10.0

        # ── QoS ─────────────────────────────────────────────────────────────
        path_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # ── Subscribers ─────────────────────────────────────────────────────
        self.create_subscription(Path,      '/planned_path', self.path_cb, path_qos)
        self.create_subscription(Odometry,  '/odom',         self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan',         self.scan_cb, 10)

        # ── Publisher ───────────────────────────────────────────────────────
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Control timer ───────────────────────────────────────────────────
        self.create_timer(1.0 / self.control_freq, self.control_loop)

        self.get_logger().info('DWA Controller started (local-frame obstacle avoidance)')

    # ────────────────────────────────────────────────────────────────────────
    def _load_params(self):
        g = self.get_parameter
        self.max_v          = g('max_linear_speed').value
        self.min_v          = g('min_linear_speed').value
        self.max_w          = g('max_angular_speed').value
        self.max_av         = g('max_linear_accel').value
        self.max_aw         = g('max_angular_accel').value
        self.v_samples      = g('v_samples').value
        self.w_samples      = g('w_samples').value
        self.sim_time       = g('sim_time').value
        self.sim_steps      = g('sim_steps').value
        self.robot_r        = g('robot_radius').value
        self.wh             = g('w_heading').value
        self.wc             = g('w_clearance').value
        self.wv             = g('w_velocity').value
        self.wpt            = g('w_path_tracking').value
        self.goal_tol       = g('goal_tolerance').value
        self.wp_tol         = g('waypoint_tolerance').value
        self.la_idx         = g('lookahead_index').value
        self.obs_downsample = g('obstacle_downsample').value
        self.control_freq   = g('control_frequency').value

    def _on_params_changed(self, params):
        mapping = {
            'w_heading': 'wh', 'w_clearance': 'wc',
            'w_velocity': 'wv', 'w_path_tracking': 'wpt',
            'lookahead_index': 'la_idx', 'robot_radius': 'robot_r',
        }
        for p in params:
            if p.name in mapping:
                setattr(self, mapping[p.name], p.value)
                self.get_logger().info(f'{p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    # ────────────────────────────────────────────────────────────────────────
    # TF — robot pose in map frame only
    # ────────────────────────────────────────────────────────────────────────

    def _update_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
            self.robot_x   = t.transform.translation.x
            self.robot_y   = t.transform.translation.y
            self.robot_yaw = quaternion_to_yaw(t.transform.rotation)
            return True
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(
                f'TF map→base_link: {e}', throttle_duration_sec=2.0)
            return False

    # ────────────────────────────────────────────────────────────────────────
    # Callbacks
    # ────────────────────────────────────────────────────────────────────────

    def path_cb(self, msg):
        if not msg.poses:
            self.active = False
            self.path   = []
            self.get_logger().warn('Empty path — stopping')
            return
        self.path     = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.wp_index = 0
        self.active   = True
        self.get_logger().info(f'Path received: {len(self.path)} waypoints')

    def odom_cb(self, msg):
        self.robot_v   = msg.twist.twist.linear.x
        self.robot_w   = msg.twist.twist.angular.z
        self.have_odom = True

    def scan_cb(self, msg):
        self.scan_ranges    = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment
        self.scan_range_max = msg.range_max

    # ────────────────────────────────────────────────────────────────────────
    # Obstacle extraction — robot LOCAL frame
    # Detects ALL obstacles lidar sees: mapped + new ones
    # No TF needed — just raw scan angles and ranges
    # ────────────────────────────────────────────────────────────────────────

    def _get_obstacles_local(self):
        """Return obstacle points in robot-local frame (x=forward, y=left)."""
        if not self.scan_ranges:
            return None
        pts = []
        for i in range(0, len(self.scan_ranges), self.obs_downsample):
            r = self.scan_ranges[i]
            if math.isnan(r) or math.isinf(r) or r <= 0.05 or r > self.scan_range_max:
                continue
            angle = self.scan_angle_min + i * self.scan_angle_inc
            pts.append((r * math.cos(angle), r * math.sin(angle)))
        return np.array(pts) if pts else None

    # ────────────────────────────────────────────────────────────────────────
    # Control loop
    # ────────────────────────────────────────────────────────────────────────

    def control_loop(self):
        if not self.active or not self.path or not self.scan_ranges:
            return
        if not self.have_odom:
            self.get_logger().warn('Waiting for /odom...', throttle_duration_sec=2.0)
            return
        if not self._update_robot_pose():
            return
        

        # Advance to closest waypoint
        path_arr  = np.array(self.path)
        robot_pos = np.array([self.robot_x, self.robot_y])
        dists     = np.linalg.norm(path_arr[self.wp_index:] - robot_pos, axis=1)
        self.wp_index += int(np.argmin(dists))

        # Check goal reached
        gx, gy = self.path[-1]
        if math.hypot(gx - self.robot_x, gy - self.robot_y) < self.goal_tol:
            self.get_logger().info('Goal reached!')
            self.stop()
            self.active = False
            return

        # Lookahead target in world frame
        target_idx = min(self.wp_index + self.la_idx, len(self.path) - 1)
        tx, ty     = self.path[target_idx]

        # Target direction in robot-local frame
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        target_angle_world = math.atan2(dy, dx)
        target_angle_local = normalize_angle(target_angle_world - self.robot_yaw)

        # Get obstacles in local frame
        obstacles_local = self._get_obstacles_local()

        # Dynamic window
        control_dt = 1.0 / self.control_freq
        sim_dt     = self.sim_time / self.sim_steps
        v_min = max(self.min_v, self.robot_v - self.max_av * control_dt)
        v_max = min(self.max_v, self.robot_v + self.max_av * control_dt)
        w_min = max(-self.max_w, self.robot_w - self.max_aw * control_dt)
        w_max = min( self.max_w, self.robot_w + self.max_aw * control_dt)

        best_score = -float('inf')
        best_v, best_w = 0.0, 0.0

        for v in np.linspace(v_min, v_max, self.v_samples):
            for w in np.linspace(w_min, w_max, self.w_samples):

                # Simulate in LOCAL frame (start at origin facing forward)
                x, y, yaw = 0.0, 0.0, 0.0
                traj = np.empty((self.sim_steps, 2))
                for s in range(self.sim_steps):
                    x   += v * math.cos(yaw) * sim_dt
                    y   += v * math.sin(yaw) * sim_dt
                    yaw += w * sim_dt
                    traj[s] = (x, y)

                # Clearance check in local frame
                if obstacles_local is not None and len(obstacles_local) > 0:
                    diff = traj[:, np.newaxis, :] - obstacles_local[np.newaxis, :, :]
                    min_clearance = float(np.sqrt((diff**2).sum(axis=2)).min())
                else:
                    min_clearance = float('inf')

                if min_clearance < self.robot_r:
                    continue

                # Heading score — align final sim yaw with target direction
                heading_err   = abs(normalize_angle(target_angle_local - yaw))
                heading_score = (math.pi - heading_err) / math.pi

                clearance_score = min(min_clearance / 2.0, 1.0)
                velocity_score  = v / self.max_v if self.max_v > 0 else 0.0

                # Path tracking — cross-track error in world frame
                world_x = self.robot_x + traj[-1, 0] * math.cos(self.robot_yaw) \
                                       - traj[-1, 1] * math.sin(self.robot_yaw)
                world_y = self.robot_y + traj[-1, 0] * math.sin(self.robot_yaw) \
                                       + traj[-1, 1] * math.cos(self.robot_yaw)
                cte        = self._cross_track_error(world_x, world_y)
                path_score = 1.0 / (1.0 + cte)

                score = (self.wh  * heading_score  +
                         self.wc  * clearance_score +
                         self.wv  * velocity_score  +
                         self.wpt * path_score)

                if score > best_score:
                    best_score = score
                    best_v, best_w = v, w

        cmd = Twist()
        if best_score == -float('inf'):
            self.get_logger().warn(
                'No safe trajectory — rotating', throttle_duration_sec=1.0)
            cmd.linear.x  = 0.0
            cmd.angular.z = self.max_w * 0.5
        else:
            cmd.linear.x  = best_v
            cmd.angular.z = best_w
        self.cmd_pub.publish(cmd)

    # ────────────────────────────────────────────────────────────────────────
    # Helpers
    # ────────────────────────────────────────────────────────────────────────

    def _cross_track_error(self, x, y):
        """Perpendicular distance from world point (x,y) to nearest path segment."""
        if len(self.path) < 2:
            px, py = self.path[0]
            return math.hypot(x - px, y - py)
        min_dist = float('inf')
        i_start  = max(0, self.wp_index - 1)
        i_end    = min(len(self.path) - 1, self.wp_index + self.la_idx + 1)
        for i in range(i_start, i_end):
            ax, ay = self.path[i]
            bx, by = self.path[i + 1]
            dx, dy = bx - ax, by - ay
            seg_len_sq = dx * dx + dy * dy
            if seg_len_sq < 1e-9:
                dist = math.hypot(x - ax, y - ay)
            else:
                t    = max(0.0, min(1.0, ((x-ax)*dx + (y-ay)*dy) / seg_len_sq))
                dist = math.hypot(x - (ax + t*dx), y - (ay + t*dy))
            if dist < min_dist:
                min_dist = dist
        return min_dist

    def stop(self):
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Robot stopped')


def main(args=None):
    rclpy.init(args=args)
    node = DWAController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
