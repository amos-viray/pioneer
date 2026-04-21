#!/usr/bin/env python3
"""
A* Path Planner Node for Pioneer Robot
Subscribes to: /map, /goal_pose, /amcl_pose
Publishes to: /planned_path
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Header
from rclpy.qos import QoSProfile, DurabilityPolicy
import heapq
import math
import numpy as np


class AStarPlanner(Node):
    def __init__(self):
        super().__init__('astar_planner')

        # State
        self.map_data = None
        self.map_info = None
        self.robot_pose = None

        # Subscribers
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        # Publisher
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/planned_path', qos)

        self.get_logger().info('A* Planner node started')

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------

    def map_callback(self, msg):
        self.map_info = msg.info
        # Convert flat occupancy grid to 2D numpy array
        self.map_data = np.array(msg.data).reshape(
            msg.info.height, msg.info.width)
        self.get_logger().info(
            f'Map received: {msg.info.width}x{msg.info.height} '
            f'@ {msg.info.resolution}m/cell')

    def pose_callback(self, msg):
        self.robot_pose = msg.pose.pose

    def goal_callback(self, msg):
        if self.map_data is None:
            self.get_logger().warn('No map received yet — cannot plan')
            return
        if self.robot_pose is None:
            self.get_logger().warn('No robot pose received yet — cannot plan')
            return

        self.get_logger().info(
            f'Goal received: ({msg.pose.position.x:.2f}, '
            f'{msg.pose.position.y:.2f})')
        self.plan(self.robot_pose.position, msg.pose.position, msg.header.frame_id)

    # -----------------------------------------------------------------------
    # Coordinate helpers
    # -----------------------------------------------------------------------

    def world_to_grid(self, wx, wy):
        """Convert world coordinates (metres) to grid cell (col, row)."""
        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution
        col = int((wx - ox) / res)
        row = int((wy - oy) / res)
        return col, row

    def grid_to_world(self, col, row):
        """Convert grid cell (col, row) to world coordinates (metres)."""
        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution
        wx = ox + (col + 0.5) * res
        wy = oy + (row + 0.5) * res
        return wx, wy

    def is_free(self, col, row):
        """Return True if the cell is within bounds and not occupied.

        FIX (bug #5): Unknown cells (-1) are now treated as traversable so
        that A* can plan through unmapped regions instead of being blocked
        by them and either failing or taking huge detours.
        """
        h, w = self.map_data.shape
        if col < 0 or col >= w or row < 0 or row >= h:
            return False
        val = self.map_data[row, col]
        # 0   = free
        # -1  = unknown  → treat as free so planning succeeds in unmapped areas
        # >50 = occupied → blocked
        return val == 0 or val == -1

    # -----------------------------------------------------------------------
    # A* algorithm
    # -----------------------------------------------------------------------

    def heuristic(self, a, b):
        """Euclidean distance heuristic."""
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2)

    def get_neighbors(self, col, row):
        """8-connected grid neighbours."""
        neighbors = []
        for dc in [-1, 0, 1]:
            for dr in [-1, 0, 1]:
                if dc == 0 and dr == 0:
                    continue
                nc, nr = col + dc, row + dr
                if self.is_free(nc, nr):
                    # Diagonal moves cost sqrt(2), straight moves cost 1
                    cost = math.sqrt(2) if dc != 0 and dr != 0 else 1.0
                    neighbors.append((nc, nr, cost))
        return neighbors

    def astar(self, start, goal):
        """
        A* search on the occupancy grid.
        start, goal: (col, row) tuples
        Returns list of (col, row) tuples from start to goal, or None.
        """
        open_heap = []          # (f, g, node)
        heapq.heappush(open_heap, (0.0, 0.0, start))

        came_from = {}
        g_score = {start: 0.0}
        closed = set()

        while open_heap:
            f, g, current = heapq.heappop(open_heap)

            if current in closed:
                continue
            closed.add(current)

            if current == goal:
                # Reconstruct path
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                path.reverse()
                return path

            col, row = current
            for nc, nr, move_cost in self.get_neighbors(col, row):
                neighbor = (nc, nr)
                if neighbor in closed:
                    continue
                tentative_g = g + move_cost
                if tentative_g < g_score.get(neighbor, float('inf')):
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal)
                    came_from[neighbor] = current
                    heapq.heappush(open_heap, (f_score, tentative_g, neighbor))

        return None  # No path found

    # -----------------------------------------------------------------------
    # Planning entry point
    # -----------------------------------------------------------------------

    def plan(self, start_pos, goal_pos, frame_id):
        # Convert world positions to grid cells
        start_cell = self.world_to_grid(start_pos.x, start_pos.y)
        goal_cell = self.world_to_grid(goal_pos.x, goal_pos.y)

        self.get_logger().info(
            f'Planning from grid {start_cell} to {goal_cell}')

        # Validate start and goal cells
        if not self.is_free(*start_cell):
            self.get_logger().warn(
                f'Start cell {start_cell} is not free — '
                'snapping to nearest free cell')
            start_cell = self.find_nearest_free(start_cell)

        if not self.is_free(*goal_cell):
            self.get_logger().warn(
                f'Goal cell {goal_cell} is not free — '
                'snapping to nearest free cell')
            goal_cell = self.find_nearest_free(goal_cell)

        if start_cell is None or goal_cell is None:
            self.get_logger().error('Could not find free start/goal cell')
            return

        # Run A*
        grid_path = self.astar(start_cell, goal_cell)

        if grid_path is None:
            self.get_logger().error('A*: No path found!')
            return

        self.get_logger().info(f'Path found with {len(grid_path)} cells')

        # Convert grid path to ROS Path message
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = frame_id

        for col, row in grid_path:
            wx, wy = self.grid_to_world(col, row)
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)
        self.get_logger().info('Path published to /planned_path')

    def find_nearest_free(self, cell, search_radius=10):
        """Search outward from cell to find the nearest free cell."""
        col, row = cell
        for r in range(1, search_radius):
            for dc in range(-r, r + 1):
                for dr in range(-r, r + 1):
                    if abs(dc) == r or abs(dr) == r:
                        nc, nr = col + dc, row + dr
                        if self.is_free(nc, nr):
                            return (nc, nr)
        return None


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
