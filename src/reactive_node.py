#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
import numpy as np


class ReactiveFollowGap(Node):

    def __init__(self):
        super().__init__('reactive_node')

        self.lidar_sub = self.create_subscription(
            LaserScan,
            '/autodrive/f1tenth_1/lidar',
            self.lidar_callback,
            10
        )

        self.steering_pub = self.create_publisher(
            Float32,
            '/autodrive/f1tenth_1/steering_command',
            10
        )

        self.throttle_pub = self.create_publisher(
            Float32,
            '/autodrive/f1tenth_1/throttle_command',
            10
        )

        self.get_logger().info('Follow The Gap Controller Started')

    def lidar_callback(self, msg):

        ranges = np.array(msg.ranges, dtype=np.float32)

        # Replace invalid readings
        ranges[~np.isfinite(ranges)] = 0.0

        # Limit LiDAR range
        ranges = np.clip(ranges, 0.0, 5.0)

        # Remove very close obstacles
        ranges[ranges < 0.15] = 0.0

        # Safety bubble around the closest obstacle
        closest_index = np.argmin(
            np.where(ranges > 0, ranges, 10.0)
        )

        bubble_size = 15

        start = max(0, closest_index - bubble_size)
        end = min(len(ranges), closest_index + bubble_size)

        ranges[start:end] = 0.0

        # Find largest free space
        free_space = ranges > 0.5

        best_start = 0
        best_end = 0
        current_start = None

        for i, free in enumerate(free_space):

            if free and current_start is None:
                current_start = i

            elif not free and current_start is not None:

                if i - current_start > best_end - best_start:
                    best_start = current_start
                    best_end = i

                current_start = None

        if current_start is not None:
            if len(ranges) - current_start > best_end - best_start:
                best_start = current_start
                best_end = len(ranges)

        if best_end <= best_start:
            self.stop_vehicle()
            return

        # Find middle of largest gap
        best_index = (best_start + best_end) // 2

        angle = msg.angle_min + best_index * msg.angle_increment

        # Steering control
        steering = np.clip(angle / 0.5, -1.0, 1.0)

        # Speed control
        speed = 0.15

        if abs(steering) > 0.5:
            speed = 0.08

        if abs(steering) > 0.8:
            speed = 0.05

        # Publish commands
        steering_msg = Float32()
        steering_msg.data = float(steering)

        throttle_msg = Float32()
        throttle_msg.data = float(speed)

        self.steering_pub.publish(steering_msg)
        self.throttle_pub.publish(throttle_msg)

    def stop_vehicle(self):

        steering_msg = Float32()
        steering_msg.data = 0.0

        throttle_msg = Float32()
        throttle_msg.data = 0.0

        self.steering_pub.publish(steering_msg)
        self.throttle_pub.publish(throttle_msg)


def main(args=None):

    rclpy.init(args=args)

    node = ReactiveFollowGap()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_vehicle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
