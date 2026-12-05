#!/usr/bin/env python3
"""Headless end-to-end FSM lidar-odometry demo (replication helper, not upstream).

Simulates a panoramic 2D lidar (360 rays, optional Gaussian range noise) moving
along a known trajectory inside a rectangular 8 m x 5 m room, publishes the scans
as sensor_msgs/LaserScan on /base_scan, starts the fsm_lidar_odometry node via
its /fsm_lidar_odometry/start service, collects every
/fsm_lidar_odometry/pose_estimate, and compares the estimated trajectory with
ground truth (expressed in the frame of the first scan).

Prints per-scan errors and a final line '[demo] ODOM: ...'. Exit code 0 when the
final position error and the RMS errors are within the thresholds.
"""
import argparse
import math
import random
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

W, H = 8.0, 5.0


def room_scan(x, y, theta, size, sigma, rng):
    ranges = []
    for i in range(size):
        a = i * 2.0 * math.pi / size + theta - math.pi
        best = float('inf')
        for d, n in ((x, (-1.0, 0.0)), (W - x, (1.0, 0.0)),
                     (y, (0.0, -1.0)), (H - y, (0.0, 1.0))):
            p = math.cos(a) * n[0] + math.sin(a) * n[1]
            if p > 1e-9:
                best = min(best, d / p)
        r = best + (rng.gauss(0.0, sigma) if sigma > 0 else 0.0)
        ranges.append(float(r))
    return ranges


def trajectory(n):
    """A curved path: forward motion with a steady turn, inside the room."""
    poses = []
    x, y, t = 2.0, 1.5, 0.0
    for k in range(n):
        poses.append((x, y, t))
        v, w = 0.05, 0.03          # 5 cm and ~1.7 deg per scan
        x += v * math.cos(t)
        y += v * math.sin(t)
        t += w
    return poses


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Demo(Node):
    def __init__(self):
        super().__init__('fsm_demo_driver')
        qos = QoSProfile(depth=100)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.poses = []
        self.create_subscription(PoseStamped, '/fsm_lidar_odometry/pose_estimate',
                                 self.poses.append, qos)
        self.pub = self.create_publisher(LaserScan, '/base_scan', 10)
        self.start_cli = self.create_client(Trigger, '/fsm_lidar_odometry/start')

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scans', type=int, default=60)
    ap.add_argument('--size', type=int, default=360)
    ap.add_argument('--sigma', type=float, default=0.0, help='range noise std [m]')
    ap.add_argument('--max-final-pos-err', type=float, default=0.10)
    ap.add_argument('--max-rms-yaw-deg', type=float, default=2.0)
    ap.add_argument('--seed', type=int, default=1)
    args = ap.parse_args()

    rng = random.Random(args.seed)
    rclpy.init()
    node = Demo()

    if not node.start_cli.wait_for_service(timeout_sec=30.0):
        print('[demo] start service never appeared'); return 2
    t0 = time.monotonic()
    while node.pub.get_subscription_count() == 0:
        if time.monotonic() - t0 > 30.0:
            print('[demo] node never subscribed to /base_scan'); return 2
        rclpy.spin_once(node, timeout_sec=0.05)

    fut = node.start_cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
    print('[demo] start service: success=%s message=%r' % (fut.result().success, fut.result().message))

    truth = trajectory(args.scans)
    x0, y0, t0_ = truth[0]
    wall = time.monotonic()
    for k, (x, y, t) in enumerate(truth):
        s = LaserScan()
        s.header.stamp.sec = 1700000000 + k // 10
        s.header.stamp.nanosec = (k % 10) * 100000000
        s.header.frame_id = 'base_laser_link'
        s.angle_min = -math.pi
        s.angle_increment = 2.0 * math.pi / args.size
        s.angle_max = math.pi - s.angle_increment
        s.scan_time = 0.1
        s.range_min = 0.0
        s.range_max = 100.0
        s.ranges = room_scan(x, y, t, args.size, args.sigma, rng)
        expected = len(node.poses) + (1 if k > 0 else 0)
        node.pub.publish(s)
        # wait for the node to finish this scan (one pose per matched scan)
        deadline = time.monotonic() + (10.0 if k > 0 else 1.0)
        while len(node.poses) < expected and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.01)
        if k == 0:
            node.spin_for(0.5)
    node.spin_for(1.0)
    elapsed = time.monotonic() - wall

    est = node.poses
    print('[demo] scans published: %d, pose estimates received: %d, wall time %.1f s'
          % (len(truth), len(est), elapsed))
    if len(est) < len(truth) - 1:
        print('[demo] RESULT: FAIL (missing pose estimates)')
        return 1
    est = est[-(len(truth) - 1):]

    c, s_ = math.cos(-t0_), math.sin(-t0_)
    se_pos, se_yaw = 0.0, 0.0
    for k in range(1, len(truth)):
        x, y, t = truth[k]
        gx = c * (x - x0) - s_ * (y - y0)
        gy = s_ * (x - x0) + c * (y - y0)
        gt = wrap(t - t0_)
        p = est[k - 1].pose
        ex, ey, et = p.position.x, p.position.y, yaw(p.orientation)
        dp = math.hypot(ex - gx, ey - gy)
        dt = abs(wrap(et - gt))
        se_pos += dp * dp
        se_yaw += dt * dt
        if k % 10 == 0 or k == len(truth) - 1:
            print('[demo] scan %3d truth (%.3f, %.3f, %6.2f deg) est (%.3f, %.3f, %6.2f deg) '
                  'pos_err %.4f m yaw_err %.3f deg'
                  % (k, gx, gy, math.degrees(gt), ex, ey, math.degrees(et), dp, math.degrees(dt)))
    n = len(truth) - 1
    rms_pos = math.sqrt(se_pos / n)
    rms_yaw = math.degrees(math.sqrt(se_yaw / n))
    path_len = sum(math.hypot(truth[i][0] - truth[i - 1][0], truth[i][1] - truth[i - 1][1])
                   for i in range(1, len(truth)))
    print('[demo] ODOM: sigma=%.3f m, %d scans, path %.2f m, final pos err %.4f m, '
          'RMS pos err %.4f m, RMS yaw err %.3f deg'
          % (args.sigma, len(truth), path_len, dp, rms_pos, rms_yaw))
    ok = dp <= args.max_final_pos_err and rms_yaw <= args.max_rms_yaw_deg
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
