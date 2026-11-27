#!/usr/bin/env python3
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener


class FastRoomExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_map = None
        self.busy = False
        self.goal_handle = None
        self.goal_start_time = None
        self.last_progress_pose = None
        self.last_progress_time = None
        self.visited_goals = []
        self.timer = self.create_timer(0.5, self.explore_step)
        self.get_logger().info('High-Speed Room Explorer active!')

    def map_cb(self, msg: OccupancyGrid):
        self.latest_map = msg

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def find_open_frontiers(self, grid_msg: OccupancyGrid):
        w = grid_msg.info.width
        h = grid_msg.info.height
        res = grid_msg.info.resolution
        ox = grid_msg.info.origin.position.x
        oy = grid_msg.info.origin.position.y

        data = np.array(grid_msg.data, dtype=np.int8).reshape((h, w))
        free = (data == 0)
        unknown = (data == -1)

        # Look slightly ahead into unknown space (2-cell dilation) so LiDAR sees deep into corners
        adj_unknown = (
            np.roll(unknown, 2, axis=0) | np.roll(unknown, -2, axis=0) |
            np.roll(unknown, 2, axis=1) | np.roll(unknown, -2, axis=1)
        )

        # Keep 11 cells (~0.55m) away from all walls/furniture so robot NEVER enters tight corners
        obs = (data > 50)
        near_obs = np.zeros_like(obs)
        for dy in range(-11, 12):
            for dx in range(-11, 12):
                near_obs |= np.roll(np.roll(obs, dy, axis=0), dx, axis=1)

        frontier_mask = free & adj_unknown & (~near_obs)
        ys, xs = np.where(frontier_mask)
        if len(xs) == 0:
            return []

        cells = {}
        for x_idx, y_idx in zip(xs, ys):
            wx = ox + (x_idx + 0.5) * res
            wy = oy + (y_idx + 0.5) * res
            key = (round(wx / 0.9), round(wy / 0.9))
            cells.setdefault(key, []).append((wx, wy))

        return [
            (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
            for pts in cells.values() if len(pts) >= 4
        ]

    def explore_step(self):
        if self.latest_map is None:
            return

        pose = self.get_robot_pose()
        if pose is None:
            return
        rx, ry = pose
        now = self.get_clock().now()

        # Instant stuck detection: if robot moves <0.12m in 4.0s, cancel and jump immediately
        if self.busy:
            if self.last_progress_pose is None:
                self.last_progress_pose = (rx, ry)
                self.last_progress_time = now
            else:
                moved = math.hypot(rx - self.last_progress_pose[0], ry - self.last_progress_pose[1])
                stalled_sec = (now - self.last_progress_time).nanoseconds / 1e9
                total_sec = (now - self.goal_start_time).nanoseconds / 1e9
                if moved > 0.15:
                    self.last_progress_pose = (rx, ry)
                    self.last_progress_time = now
                elif stalled_sec > 4.0 or total_sec > 10.0:
                    self.get_logger().info('Skipping slow spot -> next room!')
                    if self.goal_handle is not None:
                        self.goal_handle.cancel_goal_async()
                    self.busy = False
                    self.goal_handle = None
            return

        if not self.nav_client.wait_for_server(timeout_sec=0.3):
            return

        frontiers = self.find_open_frontiers(self.latest_map)
        valid = [
            f for f in frontiers
            if all(math.hypot(f[0] - vx, f[1] - vy) > 0.85 for vx, vy in self.visited_goals)
            and math.hypot(f[0] - rx, f[1] - ry) > 0.40
        ]

        if not valid:
            self.get_logger().info('FAST AUTO-MAPPING COMPLETE! Ready to save map.')
            return

        # Pick nearest open frontier for smooth, continuous room-to-room flow
        goal_x, goal_y = min(valid, key=lambda f: math.hypot(f[0] - rx, f[1] - ry))
        self.visited_goals.append((goal_x, goal_y))

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = now.to_msg()
        goal_msg.pose.pose.position.x = float(goal_x)
        goal_msg.pose.pose.position.y = float(goal_y)
        yaw = math.atan2(goal_y - ry, goal_x - rx)
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.busy = True
        self.goal_start_time = now
        self.last_progress_pose = (rx, ry)
        self.last_progress_time = now
        self.get_logger().info(f'Fast hop -> ({goal_x:.2f}, {goal_y:.2f})')
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle or not self.goal_handle.accepted:
            self.busy = False
            return
        res_future = self.goal_handle.get_result_async()
        res_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        self.busy = False
        self.goal_handle = None


def main():
    for i in range(10, 0, -1):
        print(f'Starting fast auto-mapping in {i}s... (Start screen recording now)', flush=True)
        time.sleep(1)
    rclpy.init()
    node = FastRoomExplorer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
