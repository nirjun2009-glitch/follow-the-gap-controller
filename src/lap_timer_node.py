#!/usr/bin/env python3
"""Lap timer + collision counter for the AutoDRIVE F1TENTH (ROS 2 Humble)."""
import csv

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

NS = '/autodrive/f1tenth_1'


class LapTimer(Node):
    def __init__(self):
        super().__init__('lap_timer')
        p = self.declare_parameter
        p('path_csv', '')
        p('num_laps', 10)
        p('gate_offset', 1.0)
        p('gate_half_width', 2.0)
        p('min_lap_time', 5.0)
        p('collision_dist', 0.12)
        p('out_csv', 'lap_times.csv')
        gp = lambda n: self.get_parameter(n).value
        self.num_laps = int(gp('num_laps'))
        self.half_w = gp('gate_half_width')
        self.min_lap = gp('min_lap_time')
        self.col_dist = gp('collision_dist')
        self.out_csv = gp('out_csv')

        with open(gp('path_csv')) as f:
            rows = list(csv.DictReader(f))
        xs = np.array([float(r['x']) for r in rows])
        ys = np.array([float(r['y']) for r in rows])
        k = min(5, len(xs) - 1)
        d = np.array([xs[k] - xs[0], ys[k] - ys[0]])
        d /= np.linalg.norm(d)
        self.dir = d
        self.nrm = np.array([-d[1], d[0]])
        self.gate = np.array([xs[0], ys[0]]) + gp('gate_offset') * d

        self.prev_s = None
        self.t_start = None
        self.laps = []
        self.collisions = 0
        self.in_collision = False
        self.done = False

        self.create_subscription(Point, f'{NS}/ips', self.on_ips, qos_profile_sensor_data)
        self.create_subscription(LaserScan, f'{NS}/lidar', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info('Waiting for the car to cross the start gate...')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        r = r[np.isfinite(r) & (r > 0.01)]
        hit = r.size > 0 and r.min() < self.col_dist
        if hit and not self.in_collision:
            self.collisions += 1
            self.get_logger().warn(f'Possible collision #{self.collisions}')
        self.in_collision = hit

    def on_ips(self, msg):
        if self.done:
            return
        rel = np.array([msg.x, msg.y]) - self.gate
        s = float(rel @ self.dir)
        lat = float(rel @ self.nrm)
        crossed = (self.prev_s is not None and self.prev_s < 0.0 <= s
                   and abs(lat) <= self.half_w)
        self.prev_s = s
        if not crossed:
            return

        t = self.now()
        if self.t_start is None:
            self.t_start = t
            self.get_logger().info('Lap 1 started')
            return
        lap = t - self.t_start
        if lap < self.min_lap:
            return
        self.t_start = t
        self.laps.append(lap)
        self.get_logger().info(f'Lap {len(self.laps)}: {lap:.3f} s '
                               f'(best {min(self.laps):.3f} s, collisions {self.collisions})')
        if len(self.laps) >= self.num_laps:
            self.finish()

    def finish(self):
        self.done = True
        with open(self.out_csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['lap', 'time_s'])
            for i, v in enumerate(self.laps, 1):
                w.writerow([i, f'{v:.3f}'])
            w.writerow(['best', f'{min(self.laps):.3f}'])
            w.writerow(['collisions', self.collisions])
        self.get_logger().info(f'DONE. Best {min(self.laps):.3f} s, collisions {self.collisions}')


def main():
    rclpy.init()
    node = LapTimer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
