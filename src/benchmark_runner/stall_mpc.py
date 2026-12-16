"""Freezes mpc_node with SIGSTOP once, to exercise the manager's MPC -> PP fall-back.

Fires the first time the car is within `radius` of (x, y) after `after_s` wall
seconds, holds the process stopped for `hold_s`, then resumes it with SIGCONT.
Each event is appended to `csv` with the wall time and the car's pose and speed.
"""
import argparse
import csv
import math
import os
import signal
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


def mpc_pids():
    out = subprocess.run(['pgrep', '-f', '[m]pc_path_tracking/mpc_node'],
                         capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--after-s', type=float, required=True)
    ap.add_argument('--hold-s', type=float, default=3.0)
    ap.add_argument('--x', type=float, required=True)
    ap.add_argument('--y', type=float, required=True)
    ap.add_argument('--radius', type=float, default=15.0)
    ap.add_argument('--csv', required=True)
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('stall_mpc')
    odom = {}
    node.create_subscription(Odometry, '/odom', lambda m: odom.update(msg=m),
                             qos_profile_sensor_data)
    t0 = time.time()
    with open(a.csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['wall_s', 'event', 'x_m', 'y_m', 'v_mps', 'pids'])

        def row(event, pids):
            m = odom['msg']
            p, v = m.pose.pose.position, m.twist.twist.linear
            w.writerow([f'{time.time() - t0:.3f}', event, f'{p.x:.2f}', f'{p.y:.2f}',
                        f'{math.hypot(v.x, v.y):.2f}', ' '.join(map(str, pids))])
            f.flush()

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if 'msg' not in odom or time.time() - t0 < a.after_s:
                continue
            p = odom['msg'].pose.pose.position
            if math.hypot(p.x - a.x, p.y - a.y) > a.radius:
                continue
            pids = mpc_pids()
            for pid in pids:
                os.kill(pid, signal.SIGSTOP)
            row('SIGSTOP', pids)
            end = time.time() + a.hold_s
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            for pid in pids:
                os.kill(pid, signal.SIGCONT)
            row('SIGCONT', pids)
            break
    # Idle until the runner stops the scenario, so the launch stays "alive".
    try:
        while rclpy.ok():
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
