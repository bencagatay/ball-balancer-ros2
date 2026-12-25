"""Runs the same test every time, saves the data and draws the plots for the report.

0-8 s   : ball starts 19 cm away, goes to the center
8-16 s  : push (0.5 m/s) at t = 8 s
16-34 s : circle
34-52 s : figure eight
Usage: ros2 run ball_balancer experiment [output folder]
"""
import csv
import math
import os
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from ros_gz_interfaces.msg import EntityWrench

from ball_balancer.remote import push_message

END = 52.0


class Experiment(Node):
    def __init__(self):
        super().__init__("experiment")
        self.rows, self.truth, self.seen, self.done, self.t0 = [], None, None, set(), None
        self.mode = self.create_publisher(String, "/mode", 10)
        self.push = self.create_publisher(EntityWrench, "/ball/push", 10)
        self.create_subscription(Odometry, "/ball/truth", self.on_truth, 10)
        self.create_subscription(PointStamped, "/ball/position", self.on_seen, 10)
        self.create_subscription(PointStamped, "/ball/target", self.on_target, 10)

    def on_truth(self, m):
        self.truth = m.pose.pose.position

    def on_seen(self, m):
        self.seen = m.point

    def once(self, name, action):
        if name not in self.done:
            self.done.add(name)
            action()

    def on_target(self, m):
        if self.truth is None or self.seen is None:
            return
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        self.rows.append((t, m.point.x, m.point.y, self.truth.x, self.truth.y, self.seen.x, self.seen.y))
        if t >= 8:
            self.once("push", lambda: self.push.publish(push_message(0.4, 0.3)))
        if t >= 16:
            self.once("circle", lambda: self.mode.publish(String(data="circle")))
        if t >= 34:
            self.once("eight", lambda: self.mode.publish(String(data="eight")))


def settle(t, e, start, end, band=0.01):
    """Time after which the error stays below `band` metres."""
    s = (t >= start) & (t < end)
    late = np.nonzero(e[s] > band)[0]
    return 0.0 if len(late) == 0 else float(t[s][late[-1]] - start)


def report(rows, folder):
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, "data.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow("t target_x target_y true_x true_y seen_x seen_y".split())
        w.writerows(rows)
    t, rx, ry, x, y, sx, sy = np.array(rows).T
    e = np.hypot(x - rx, y - ry)
    rms = lambda v, a, b: 1000 * math.sqrt(np.mean(v[(t >= a) & (t < b)] ** 2))
    lines = [
        f"start error              : {1000 * e[0]:.0f} mm",
        f"settling time (1 cm)     : {settle(t, e, 0, 8):.2f} s",
        f"steady error (5-8 s)     : {rms(e, 5, 8):.1f} mm RMS",
        f"push: largest deviation  : {1000 * e[(t >= 8) & (t < 16)].max():.0f} mm",
        f"push: recovery (1 cm)    : {settle(t, e, 8, 16):.2f} s",
        f"circle tracking error    : {rms(e, 22, 34):.1f} mm RMS",
        f"figure eight error       : {rms(e, 40, 52):.1f} mm RMS",
        f"camera measurement error : {rms(np.hypot(sx - x, sy - y), 0, 52):.1f} mm RMS",
    ]
    text = "\n".join(lines)
    open(os.path.join(folder, "results.txt"), "w").write(text + "\n")
    print("\n" + text + "\n\nSaved to: " + os.path.abspath(folder))

    fig, ax = plt.subplots(figsize=(8, 3.4), layout="constrained")
    s = t < 16
    ax.plot(t[s], 100 * x[s], color="#1f5fa8", label="x")
    ax.plot(t[s], 100 * y[s], color="#d1621b", label="y")
    ax.axhline(0, color="0.5", lw=0.8)
    ax.axvline(8, color="0.5", ls="--", lw=0.8)
    ax.annotate("push", (8, ax.get_ylim()[1]), xytext=(4, -12), textcoords="offset points")
    ax.set(xlabel="time (s)", ylabel="ball position (cm)", title="Balancing and push recovery")
    ax.legend(frameon=False)
    fig.savefig(os.path.join(folder, "balance.png"), dpi=200)

    fig, axes = plt.subplots(1, 2, figsize=(8, 4.2), layout="constrained")
    for a, (p, q, name) in zip(axes, [(22, 34, "Circle"), (40, 52, "Figure eight")]):
        s = (t >= p) & (t < q)
        a.plot(100 * ry[s], 100 * rx[s], color="0.55", lw=3, label="target")
        a.plot(100 * y[s], 100 * x[s], color="#d1621b", lw=1.2, label="ball")
        a.set(title=name, xlabel="y (cm)", ylabel="x (cm)", aspect="equal", xlim=(18, -18), ylim=(-18, 18))
    axes[0].legend(frameon=False, loc="upper right")
    fig.savefig(os.path.join(folder, "tracking.png"), dpi=200)


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "results"
    rclpy.init()
    node = Experiment()
    size, changed = 0, time.time()
    while rclpy.ok() and not (node.rows and node.rows[-1][0] > END):
        rclpy.spin_once(node, timeout_sec=0.5)
        if len(node.rows) != size:
            size, changed = len(node.rows), time.time()
        elif size and time.time() - changed > 15:
            sys.exit("The ball left the plate at t = %.1f s" % node.rows[-1][0])
    report(node.rows, folder)


if __name__ == "__main__":
    main()
