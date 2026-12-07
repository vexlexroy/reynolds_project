#!/usr/bin/env python3
"""Record robot trajectories live and draw them on the map, with every goal that was sent.

Start it BEFORE you send the first goal, then stop it with Ctrl+C (or use --duration):

    python3 src/reynolds_rules/scripts/plot_trajectories.py --robots 10 --name random_10x10

Subscribes to:
    /robot_<i>/odom   robot positions
    /goal_pose        every goal sent (e.g. RViz "2D Goal Pose"); the last one is the final goal
    /map              obstacles (published once by the map server, so transient_local QoS)
Draws: obstacles, one trajectory per robot (hollow circle = start, filled = end),
the swarm centroid (dashed), intermediate goals (numbered) and the final goal (red star).
"""
import argparse
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402


class Recorder(Node):
    def __init__(self, n_robots):
        super().__init__("trajectory_recorder")
        self.paths = {i: [] for i in range(n_robots)}
        self.latest = {}
        self.centroid = []
        self.goals = []
        self.grid = None
        for i in range(n_robots):
            self.create_subscription(Odometry, f"/robot_{i}/odom", lambda m, i=i: self.on_odom(i, m), 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_timer(0.2, self.on_timer)  # centroid sampled at 5 Hz

    def on_odom(self, i, msg):
        p = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.latest[i] = p
        path = self.paths[i]
        if not path or np.hypot(p[0] - path[-1][0], p[1] - path[-1][1]) > 0.005:  # keep points 5 mm apart
            path.append(p)

    def on_goal(self, msg):
        self.goals.append((msg.pose.position.x, msg.pose.position.y))
        self.get_logger().info(f"goal {len(self.goals)}: ({self.goals[-1][0]:.2f}, {self.goals[-1][1]:.2f})")

    def on_map(self, msg):
        self.grid = msg

    def on_timer(self):
        if self.latest:
            pts = np.array(list(self.latest.values()))
            self.centroid.append(pts.mean(axis=0))


def draw(rec, name, out):
    fig, ax = plt.subplots(figsize=(7.5, 7.5))
    g = rec.grid
    if g is not None:
        info = g.info
        occ = (np.array(g.data, dtype=np.int16).reshape(info.height, info.width) >= 65).astype(float)
        x0, y0, res = info.origin.position.x, info.origin.position.y, info.resolution
        ax.imshow(occ, origin="lower", cmap="gray_r", vmin=0, vmax=1, interpolation="nearest",
                  extent=(x0, x0 + info.width * res, y0, y0 + info.height * res))
        ax.set_xlim(x0, x0 + info.width * res)
        ax.set_ylim(y0, y0 + info.height * res)

    colors = plt.cm.tab10.colors
    for i, path in rec.paths.items():
        if not path:
            continue
        p = np.array(path)
        c = colors[i % len(colors)]
        ax.plot(p[:, 0], p[:, 1], color=c, lw=1.3)
        ax.plot(*p[0], "o", ms=8, mfc="white", mec=c, mew=1.5)   # start: hollow
        ax.plot(*p[-1], "o", ms=8, color=c)                      # end: filled

    if len(rec.centroid) > 1:
        cpts = np.array(rec.centroid)
        ax.plot(cpts[:, 0], cpts[:, 1], "k--", lw=1.6, label="težište")

    for k, (gx, gy) in enumerate(rec.goals[:-1], start=1):          # intermediate goals
        ax.plot(gx, gy, "*", ms=16, color="orange", mec="black", mew=0.8,
                label="međucilj" if k == 1 else None, zorder=5)
        ax.annotate(str(k), (gx, gy), textcoords="offset points", xytext=(7, 7), fontsize=10, weight="bold")
    if rec.goals:                                                    # final goal
        gx, gy = rec.goals[-1]
        ax.plot(gx, gy, "*", ms=20, color="red", label="cilj", zorder=6)
        if len(rec.goals) > 1:
            ax.annotate(str(len(rec.goals)), (gx, gy), textcoords="offset points", xytext=(8, 8),
                        fontsize=10, weight="bold")

    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(f"Putanje robota ({name})\nprazni krug = početak, puni krug = kraj")
    if rec.goals or len(rec.centroid) > 1:
        ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"saved {out}  ({sum(map(len, rec.paths.values()))} trajectory points, {len(rec.goals)} goals)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", type=int, default=10)
    ap.add_argument("--name", default="", help="map name for the title, e.g. random_10x10")
    ap.add_argument("--out", default="trajectories.png")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = until Ctrl+C)")
    args = ap.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we handle Ctrl+C ourselves, then draw
    rec = Recorder(args.robots)
    print("recording... press Ctrl+C to stop and save the image")
    end = time.time() + args.duration if args.duration > 0 else None
    try:
        while end is None or time.time() < end:
            rclpy.spin_once(rec, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    draw(rec, args.name, args.out)
    rec.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
