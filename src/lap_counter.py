#!/usr/bin/env python3
"""Counts laps from odometry and flags probable collisions from lidar."""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class LapCounter(Node):
    def __init__(self):
        super().__init__('lap_counter')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('target_laps', 10)
        self.declare_parameter('leave_radius', 5.0)
        self.declare_parameter('return_radius', 1.5)
        self.declare_parameter('collision_dist', 0.20)

        self.start = None
        self.left = False
        self.laps = 0
        self.t_lap = None
        self.collided = False

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.odom_cb, 10)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.scan_cb, 10)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = (p.x, p.y)
            self.t_lap = now
            self.get_logger().info(f'Start recorded at ({p.x:.2f}, {p.y:.2f})')
            return
        d = math.hypot(p.x - self.start[0], p.y - self.start[1])
        if d > self.get_parameter('leave_radius').value:
            self.left = True
        elif self.left and d < self.get_parameter('return_radius').value:
            self.left = False
            self.laps += 1
            self.get_logger().info(f'Lap {self.laps} done in {now - self.t_lap:.1f}s')
            self.t_lap = now
            if self.laps >= self.get_parameter('target_laps').value:
                self.get_logger().info('TARGET LAPS COMPLETED - stop the rosbag now.')

    def scan_cb(self, msg):
        valid = [x for x in msg.ranges if math.isfinite(x) and x > msg.range_min]
        if valid and min(valid) < self.get_parameter('collision_dist').value \
                and not self.collided:
            self.collided = True
            self.get_logger().error(
                f'PROBABLE COLLISION during lap {self.laps + 1} - run is invalid.')


def main():
    rclpy.init()
    node = LapCounter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
