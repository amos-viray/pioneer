#!/usr/bin/env python3
"""
Pure Pursuit Path Following Controller for Pioneer Robot
Subscribes to: /planned_path, /odom
Publishes to:  /cmd_vel
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist
import math


def normalize_angle(angle):
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_to_yaw(q):
    """Extract yaw from quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')

        # --- Tunable parameters ---
        self.declare_parameter('lookahead_distance', 0.5)   # metres
        self.declare_parameter('linear_speed', 0.3)         # m/s
        self.declare_parameter('max_angular_speed', 1.0)    # rad/s
        self.declare_parameter('goal_tolerance', 0.3)       # metres
        self.declare_parameter('control_frequency', 10.0)   # Hz

        self.lookahead_dist = self.get_parameter('lookahead_distance').value
        self.linear_speed   = self.get_parameter('linear_speed').value
        self.max_angular    = self.get_parameter('max_angular_speed').value
        self.goal_tol       = self.get_parameter('goal_tolerance').value
        freq                = self.get_parameter('control_frequency').value

        # --- State ---
        self.path       = []          # list of (x, y) waypoints
        self.robot_x    = 0.0
        self.robot_y    = 0.0
        self.robot_yaw  = 0.0
        self.active     = False
        self.path_index = 0           # current lookahead search start

        # --- QoS for path (match planner's TRANSIENT_LOCAL) ---
        path_qos = QoSProfile(depth=10,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # --- Subscribers ---
        self.path_sub = self.create_subscription(
            Path, '/planned_path', self.path_callback, path_qos)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # --- Publisher ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- Control loop timer ---
        self.timer = self.create_timer(1.0 / freq, self.control_loop)

        self.get_logger().info('Pure Pursuit Controller started')
        self.get_logger().info(
            f'  lookahead={self.lookahead_dist}m  '
            f'speed={self.linear_speed}m/s  '
            f'goal_tol={self.goal_tol}m')

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------

    def path_callback(self, msg):
        if not msg.poses:
            self.get_logger().warn('Received empty path — stopping')
            self.active = False
            self.path = []
            return

        self.path = [(p.pose.position.x, p.pose.position.y)
                     for p in msg.poses]
        self.path_index = 0
        self.active = True
        self.get_logger().info(
            f'New path received with {len(self.path)} waypoints')

    def odom_callback(self, msg):
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = quaternion_to_yaw(msg.pose.pose.orientation)

    # -----------------------------------------------------------------------
    # Control loop
    # -----------------------------------------------------------------------

    def control_loop(self):
        if not self.active or not self.path:
            return

        # Check if we've reached the final goal
        gx, gy = self.path[-1]
        dist_to_goal = math.hypot(gx - self.robot_x, gy - self.robot_y)
        if dist_to_goal < self.goal_tol:
            self.get_logger().info('Goal reached!')
            self.stop_robot()
            self.active = False
            return

        # Find lookahead point
        lookahead_pt = self.find_lookahead_point()
        if lookahead_pt is None:
            # Robot has passed all waypoints — drive straight to goal
            lookahead_pt = self.path[-1]

        lx, ly = lookahead_pt

        # Transform lookahead point to robot frame
        dx = lx - self.robot_x
        dy = ly - self.robot_y
        local_x =  dx * math.cos(self.robot_yaw) + dy * math.sin(self.robot_yaw)
        local_y = -dx * math.sin(self.robot_yaw) + dy * math.cos(self.robot_yaw)

        # Pure pursuit curvature: κ = 2y / L²
        L = math.hypot(local_x, local_y)
        if L < 1e-6:
            return

        curvature = 2.0 * local_y / (L * L)

        # Convert curvature to angular velocity
        angular = curvature * self.linear_speed

        # Clamp angular velocity
        angular = max(-self.max_angular, min(self.max_angular, angular))

        # Slow down near goal
        speed = self.linear_speed
        if dist_to_goal < 1.0:
            speed = self.linear_speed * (dist_to_goal / 1.0)
            speed = max(0.05, speed)  # minimum speed to keep moving

        # Publish cmd_vel
        cmd = Twist()
        cmd.linear.x  = speed
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)

    # -----------------------------------------------------------------------
    # Helpers
    # -----------------------------------------------------------------------

    def find_lookahead_point(self):
        """
        Find the first waypoint ahead of the robot that is at least
        lookahead_distance away.
        """
        for i in range(self.path_index, len(self.path)):
            px, py = self.path[i]
            dist = math.hypot(px - self.robot_x, py - self.robot_y)
            if dist >= self.lookahead_dist:
                self.path_index = i  # advance search start
                return (px, py)
        return None

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x  = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)
        self.get_logger().info('Robot stopped')


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
