#!/usr/bin/env python3
"""Plots for a Reynolds-rules rosbag (Stage + reynolds_node).

Run it inside the sourced container shell, from the workspace root:

    python3 src/reynolds_rules/scripts/plot_bag.py reynolds_bag

The bag does not contain the node's parameters, so the configuration printed on
every plot has to come from you. In order of preference:
  1. --params-yaml FILE   output of `ros2 param dump /reynolds_node > FILE` (records
                          what the node really used; run it while the node is up)
  2. --cmd '...'          the `ros2 run ... -p name:=value` command you started it with
  3. <bag>/params.yaml or <bag>/command.txt, picked up automatically if present
If none of these is available the script falls back to the first test run's command
and prints "ASSUMED, NOT RECORDED" on every figure, so a wrong label cannot go unnoticed.

Figures written to --out (default: plots/<bag name>/):
    01_velocity_robot<N>.png      commanded (cmd_vel) vs actual (odom) velocity, per --robot
    02_accelerations_robot<N>.png separation / alignment / cohesion / total acceleration,
                                  one figure for every robot whose accelerations were logged
    03_trajectories.png           paths of all robots
    04_swarm_metrics.png          min distance, swarm size, speed, alignment, groups
    config.json                   the configuration that was printed on the plots

Notes
  * The node publishes /acceleration_<rule>_robot_<N> only for the robots it was coded to
    log. Bags recorded with the older unsuffixed /acceleration_<rule> topics count as robot 0.
  * Everything is placed on the bag's receive-time axis (seconds since the first
    recorded message), so cmd_vel, odom and the acceleration topics line up.
  * Odometry velocities are in the robot frame. The robots never rotate, so this
    equals the world frame here.
"""
import argparse
import ast
import json
import re
import shlex
import textwrap
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402

DEFAULT_CMD = (
    'ros2 run reynolds_rules reynolds_node --ros-args -p num_robots:=10 '
    '-p neighbour_radius:=1.5 -p FOV:=360.0 -p weights:="[1.0,1.0,1.0]"'
)

# Parameter defaults declared in reynolds_node.cpp (used only to fill in what the
# command did not set; such values are tagged "(default)" on the plots).
NODE_DEFAULTS = {
    "num_robots": 10,
    "FOV": 360.0,
    "neighbour_radius": 0.3,
    "weights": [1.0, 1.0, 1.0],
}
CORE_KEYS = ("num_robots", "neighbour_radius", "FOV", "weights")

# From sphero_stage/config/worlds/definitions.inc
STAGE_VELOCITY_BOUND = 1.0      # m/s per axis
ROBOT_SIZE = 0.075              # m

RULES = ("separation", "alignment", "cohesion", "total")
# /acceleration_<rule>_robot_<N>; the older unsuffixed /acceleration_<rule> topics mean robot 0
ACC_TOPIC = re.compile(r"/acceleration_(separation|alignment|cohesion|total)(?:_robot_(\d+))?")
ROBOT_TOPIC = re.compile(r"/robot_(\d+)/(odom|cmd_vel)")

# ---- style: validated categorical slots 1-3 + neutral ink for the "total" -------
SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK2 = "#52514e"
GRID = "#e7e6e2"
AXIS = "#b9b8b3"
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
TOTAL_INK = "#2b2b2a"
MUTED = "#b4b3ad"
RULE_COLOR = {"separation": BLUE, "alignment": ORANGE, "cohesion": AQUA, "total": TOTAL_INK}
RULE_WEIGHT_INDEX = {"separation": 0, "alignment": 1, "cohesion": 2}

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "axes.edgecolor": AXIS, "axes.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "grid.linestyle": "-",
    "axes.axisbelow": True,
    "axes.titlelocation": "left", "axes.titlesize": 11, "axes.titleweight": "bold",
    "axes.titlecolor": INK, "axes.labelsize": 10, "xtick.labelsize": 9, "ytick.labelsize": 9,
    "legend.frameon": False, "legend.fontsize": 9, "lines.solid_capstyle": "round",
    "font.size": 10,
})


# ------------------------------------------------------------------ configuration
def parse_value(text):
    """'1.5' -> 1.5, '[1.0,1.0,1.0]' -> list, 'true' -> True, otherwise the string."""
    lowered = {"true": "True", "false": "False"}.get(text.lower(), text)
    try:
        return ast.literal_eval(lowered)
    except (ValueError, SyntaxError):
        return text


def params_from_command(cmd):
    """Collect every `-p name:=value` from a `ros2 run ... --ros-args ...` command."""
    tokens = shlex.split(cmd)
    found = {}
    for k, tok in enumerate(tokens[:-1]):
        if tok in ("-p", "--param"):
            name, sep, value = tokens[k + 1].partition(":=")
            if sep:
                found[name] = parse_value(value)
    return found


def params_from_yaml(path):
    """Read the output of `ros2 param dump <node>`."""
    doc = yaml.safe_load(Path(path).read_text())
    node = next(iter(doc.values()))
    values = dict(node["ros__parameters"])
    values.pop("use_sim_time", None)
    return values


class Config:
    """The node configuration that is printed on every figure, and where it came from."""

    def __init__(self, explicit, source, command=None, assumed=False):
        self.explicit = dict(explicit)
        self.params = {**NODE_DEFAULTS, **self.explicit}
        self.source, self.command, self.assumed = source, command, assumed


def load_config(args, bag):
    if args.params_yaml:
        return Config(params_from_yaml(args.params_yaml), f"params file {Path(args.params_yaml).name}")
    if args.cmd:
        return Config(params_from_command(args.cmd), "command line (--cmd)", args.cmd)
    if (bag / "params.yaml").exists():
        return Config(params_from_yaml(bag / "params.yaml"), f"{bag.name}/params.yaml")
    if (bag / "command.txt").exists():
        cmd = (bag / "command.txt").read_text().strip()
        return Config(params_from_command(cmd), f"{bag.name}/command.txt", cmd)
    return Config(params_from_command(DEFAULT_CMD), "ASSUMED, NOT RECORDED", DEFAULT_CMD, assumed=True)


def fmt_list(values):
    return "[" + ", ".join(f"{v:g}" for v in values) + "]"


def config_footer(cfg, robots_in_bag, note):
    params, explicit = cfg.params, cfg.explicit

    def tag(key):
        return "" if key in explicit else " (default)"

    robots = f"robots {robots_in_bag}"
    if params["num_robots"] != robots_in_bag:
        robots += f" (config says {params['num_robots']})"
    head = "Configuration (ASSUMED, NOT RECORDED WITH THIS BAG)" if cfg.assumed else "Configuration"
    line = (f"{head}:  {robots}   ·   neighbour radius {params['neighbour_radius']:g} m"
            f"{tag('neighbour_radius')}   ·   FOV {params['FOV']:g}°{tag('FOV')}   ·   "
            f"weights [sep, ali, coh] = {fmt_list(params['weights'])}{tag('weights')}")
    extras = [f"{k} = {v}" for k, v in params.items() if k in explicit and k not in CORE_KEYS]
    if extras:
        line += "   ·   " + "   ·   ".join(extras)
    lines = [line]
    if cfg.command:
        lines.append("Run command:  " + cfg.command)
    if cfg.assumed:
        lines.append("Pass --cmd or --params-yaml (or save params.yaml in the bag folder) to label this correctly.")
    if note:
        lines.append("Note:  " + note)
    return lines


# ------------------------------------------------------------------------- bag io
class Series:
    """Time stamps (seconds) plus an (n, k) value array."""

    def __init__(self, t, v):
        self.t, self.v = t, v


def read_bag(bag_dir):
    meta = yaml.safe_load((bag_dir / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag_dir), storage_id=meta["storage_identifier"]),
                ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {name: get_message(typ) for name, typ in types.items()
               if ROBOT_TOPIC.fullmatch(name) or ACC_TOPIC.fullmatch(name)}

    rows = defaultdict(list)  # key -> list of (t_ns, *values)
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        cls = classes.get(topic)
        if cls is None:
            continue
        m = deserialize_message(raw, cls)
        acc_match = ACC_TOPIC.fullmatch(topic)
        if acc_match:
            rule, rid = acc_match.groups()
            rows[("acc", (int(rid or 0), rule))].append((t_ns, m.x, m.y))
            continue
        rid, kind = ROBOT_TOPIC.fullmatch(topic).groups()
        if kind == "cmd_vel":
            rows[("cmd", int(rid))].append((t_ns, m.linear.x, m.linear.y))
        else:
            p, v = m.pose.pose.position, m.twist.twist.linear
            rows[("odom", int(rid))].append((t_ns, p.x, p.y, v.x, v.y))

    t0 = min(r[0][0] for r in rows.values())
    cmd, odom, acc = {}, {}, {}
    for (kind, key), data in rows.items():
        t = (np.array([r[0] for r in data], dtype=np.int64) - t0) / 1e9
        v = np.array([r[1:] for r in data], dtype=float)
        if kind == "acc":                      # acc[robot][rule]
            acc.setdefault(key[0], {})[key[1]] = Series(t, v)
        else:
            {"cmd": cmd, "odom": odom}[kind][key] = Series(t, v)
    every = [*cmd.values(), *odom.values(), *(s for per_robot in acc.values() for s in per_robot.values())]
    duration = max(s.t[-1] for s in every)
    return cmd, odom, acc, duration


def total_check(per_rule):
    """Sanity check that the logged total equals separation + alignment + cohesion.

    The four topics are published in the same control tick, but a recording can start or stop between
    two of them, leaving one topic with an extra message at either end. Comparing by index would then be
    off by one sample, so every total sample is paired with the nearest-in-time sample of each rule.
    Returns (largest residual, largest time gap used for pairing)."""
    t_total = per_rule["total"].t
    parts, worst_gap = 0.0, 0.0
    for rule in ("separation", "alignment", "cohesion"):
        s = per_rule[rule]
        nearest = np.abs(s.t[None, :] - t_total[:, None]).argmin(axis=1)
        worst_gap = max(worst_gap, float(np.abs(s.t[nearest] - t_total).max()))
        parts = parts + s.v[nearest]
    return float(np.abs(per_rule["total"].v - parts).max()), worst_gap


# --------------------------------------------------------------- swarm metrics
def resample_swarm(odom, hz):
    ids = sorted(odom)
    start = max(odom[i].t[0] for i in ids)
    end = min(odom[i].t[-1] for i in ids)
    grid = np.arange(start, end, 1.0 / hz)
    pos = np.stack([np.column_stack([np.interp(grid, odom[i].t, odom[i].v[:, c]) for c in (0, 1)])
                    for i in ids], axis=1)            # (T, N, 2)
    vel = np.stack([np.column_stack([np.interp(grid, odom[i].t, odom[i].v[:, c]) for c in (2, 3)])
                    for i in ids], axis=1)
    return grid, pos, vel


def swarm_metrics(pos, vel, radius):
    n = pos.shape[1]
    dist = np.linalg.norm(pos[:, :, None, :] - pos[:, None, :, :], axis=-1)   # (T, N, N)
    off_diag = dist + np.where(np.eye(n, dtype=bool), np.inf, 0.0)
    min_dist = off_diag.min(axis=(1, 2))
    centroid = pos.mean(axis=1, keepdims=True)
    swarm_radius = np.linalg.norm(pos - centroid, axis=-1).mean(axis=1)
    speed = np.linalg.norm(vel, axis=-1)
    mean_speed = speed.mean(axis=1)

    moving = speed > 0.01
    unit = np.where(moving[..., None], vel / np.maximum(speed, 1e-12)[..., None], 0.0)
    alignment = np.linalg.norm(unit.sum(axis=1), axis=-1) / np.maximum(moving.sum(axis=1), 1)
    alignment = np.where(moving.sum(axis=1) >= 2, alignment, np.nan)

    groups = np.zeros(len(pos), dtype=int)
    for k in range(len(pos)):
        parent = list(range(n))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        for a in range(n):
            for b in range(a + 1, n):
                if dist[k, a, b] < radius:
                    parent[find(a)] = find(b)
        groups[k] = len({find(a) for a in range(n)})
    return min_dist, swarm_radius, mean_speed, alignment, groups


# ----------------------------------------------------------------- plot helpers
def new_figure(nrows, height_per_row, width=11.0, **kwargs):
    return plt.subplots(nrows, 1, figsize=(width, height_per_row * nrows + 0.3), **kwargs)


def finish(fig, path, title, subtitle, footer_lines):
    w, h = fig.get_size_inches()
    chars = int((w - 0.5) * 15.5)  # footer text is 8 pt: wrap each line to this figure's width
    footer_lines = [piece for line in footer_lines
                    for piece in textwrap.wrap(line, chars, subsequent_indent="      ")]
    header, footer = 0.95, 0.30 + 0.17 * len(footer_lines)
    fig.tight_layout(rect=(0, footer / h, 1, 1 - header / h))
    fig.text(0.012, 1 - 0.30 / h, title, fontsize=14, fontweight="bold", color=INK, va="center")
    fig.text(0.012, 1 - 0.58 / h, subtitle, fontsize=10, color=INK2, va="center")
    for k, line in enumerate(footer_lines):
        fig.text(0.012, (footer - 0.20 - 0.17 * k) / h, line, fontsize=8, color=INK2,
                 va="center", family="DejaVu Sans")
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  wrote {path}")


def style_axes(ax, ylabel, duration):
    ax.set_ylabel(ylabel)
    ax.set_xlim(0, duration)
    ax.ticklabel_format(axis="y", useOffset=False)


LEGEND_ABOVE = dict(loc="lower right", bbox_to_anchor=(1.0, 1.0), borderaxespad=0.1)


def plot_velocity(rid, cmd, odom, duration, path, footer, subtitle):
    c, o = cmd[rid], odom[rid]
    fig, axes = new_figure(3, 2.7, sharex=True)
    panels = [("vx  [m/s]", 0), ("vy  [m/s]", 1), ("speed |v|  [m/s]", None)]
    peak = max(np.abs(c.v).max(), np.abs(o.v[:, 2:4]).max())
    near_limit = peak > 0.8
    lim = max(peak, 0.02) * 1.15                      # vx and vy share one scale, so noise stays noise
    for ax, (label, k) in zip(axes, panels):
        yc = np.hypot(c.v[:, 0], c.v[:, 1]) if k is None else c.v[:, k]
        yo = np.hypot(o.v[:, 2], o.v[:, 3]) if k is None else o.v[:, 2 + k]
        # commanded drawn wider underneath, actual on top, so both stay visible where they coincide
        ax.plot(c.t, yc, drawstyle="steps-post", color=BLUE, lw=3.4, label="commanded  (/robot_%d/cmd_vel)" % rid)
        ax.plot(o.t, yo, color=ORANGE, lw=1.3, label="actual  (/robot_%d/odom)" % rid)
        if k is not None:
            ax.set_ylim(-lim, lim)
            ax.axhline(0, color=AXIS, lw=0.8)
        if near_limit and k is not None:
            for sign in (1, -1):
                ax.axhline(sign * STAGE_VELOCITY_BOUND, color=INK2, lw=0.8, alpha=0.7)
            ax.text(0.005, STAGE_VELOCITY_BOUND, " Stage velocity limit ±1 m/s", transform=ax.get_yaxis_transform(),
                    fontsize=8, color=INK2, va="bottom")
        style_axes(ax, label, duration)
    axes[0].legend(ncol=2, **LEGEND_ABOVE)
    axes[-1].set_xlabel("time since first message  [s]")
    finish(fig, path, f"Commanded vs actual velocity, robot {rid}", subtitle, footer)


def plot_accelerations(acc, params, accel_robot, duration, path, footer, subtitle):
    names = ["separation", "alignment", "cohesion", "total"]
    fig, axes = new_figure(5, 2.15, sharex=True)
    for ax, name in zip(axes, names):
        s = acc[name]
        color = RULE_COLOR[name]
        ax.plot(s.t, s.v[:, 0], color=color, lw=1.6, label="x component")
        ax.plot(s.t, s.v[:, 1], color=color, lw=1.6, ls=(0, (4, 2)), label="y component")
        ax.axhline(0, color=AXIS, lw=0.8)
        if name == "total":
            title = "Total  (sum of the three weighted rules)"
        else:
            title = f"{name.capitalize()}   (weight {params['weights'][RULE_WEIGHT_INDEX[name]]:g})"
        ax.set_title(title, fontsize=11, pad=4)
        style_axes(ax, "acceleration  [m/s²]", duration)
        ax.legend(ncol=2, **LEGEND_ABOVE)
    mag = axes[-1]
    for name in names:
        s = acc[name]
        mag.plot(s.t, np.hypot(s.v[:, 0], s.v[:, 1]), color=RULE_COLOR[name], lw=2.0 if name == "total" else 1.5,
                 label=name)
    mag.set_title("Magnitude of each term", fontsize=11, pad=4)
    style_axes(mag, "|a|  [m/s²]", duration)
    mag.legend(ncol=4, **LEGEND_ABOVE)
    mag.set_xlabel("time since first message  [s]")
    finish(fig, path, f"Acceleration of robot {accel_robot} by rule", subtitle, footer)


def plot_trajectories(odom, focus_ids, path, footer, subtitle):
    fig, ax = plt.subplots(figsize=(8.6, 8.4))
    colors = dict(zip(focus_ids, (BLUE, ORANGE, AQUA)))   # emphasis: at most three robots get a hue
    for rid in sorted(odom):
        if rid in colors:
            continue
        ax.plot(odom[rid].v[:, 0], odom[rid].v[:, 1], color=MUTED, lw=1.3, zorder=2)
        ax.plot(*odom[rid].v[0, :2], "o", color=INK2, ms=6, mec=SURFACE, mew=1.2, zorder=3)
        ax.plot(*odom[rid].v[-1, :2], "D", color=INK2, ms=6, mec=SURFACE, mew=1.2, zorder=3)
    for rid, color in colors.items():
        f = odom[rid]
        ax.plot(f.v[:, 0], f.v[:, 1], color=color, lw=2.2, zorder=4)
        ax.plot(*f.v[0, :2], "o", color=color, ms=8, mec=SURFACE, mew=1.5, zorder=5)
        ax.plot(*f.v[-1, :2], "D", color=color, ms=8, mec=SURFACE, mew=1.5, zorder=5)
        ax.annotate(f"robot {rid}", f.v[-1, :2], textcoords="offset points", xytext=(8, 8), fontsize=10, color=INK)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x  [m]")
    ax.set_ylabel("y  [m]")
    handles = [Line2D([], [], color=c, lw=2.2, label=f"robot {rid} (accelerations logged)")
               for rid, c in colors.items()]
    handles += [
        Line2D([], [], color=MUTED, lw=1.3, label="other robots"),
        Line2D([], [], color=INK2, marker="o", ls="", ms=6, label="start"),
        Line2D([], [], color=INK2, marker="D", ls="", ms=6, label="end"),
    ]
    ax.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2, borderaxespad=0.3)
    finish(fig, path, "Robot trajectories", subtitle, footer)


def plot_metrics(grid, metrics, radius, duration, path, footer, subtitle):
    min_dist, swarm_radius, mean_speed, alignment, groups = metrics
    fig, axes = new_figure(5, 2.15, sharex=True)
    series = [
        ("Closest pair of robots", "distance  [m]", min_dist),
        ("Swarm size  (mean distance of robots to their centroid)", "distance  [m]", swarm_radius),
        ("Mean speed", "speed  [m/s]", mean_speed),
        ("Velocity alignment  (1 = all moving robots head the same way, 0 = headings cancel out)",
         "alignment  [0–1]", alignment),
        (f"Neighbour groups  (robots linked if closer than {radius:g} m; FOV ignored)", "groups  [count]", groups),
    ]
    for ax, (title, ylabel, y) in zip(axes, series):
        step = "steps-post" if y is groups else "default"
        ax.plot(grid, y, color=BLUE, lw=2.0, drawstyle=step)
        ax.set_title(title, fontsize=11, pad=4)
        style_axes(ax, ylabel, duration)
        ax.set_ylim(bottom=0)
    axes[0].axhline(ROBOT_SIZE, color=INK2, lw=0.8, alpha=0.7)
    axes[0].text(0.005, ROBOT_SIZE, f" robot size {ROBOT_SIZE} m", transform=axes[0].get_yaxis_transform(),
                 fontsize=8, color=INK2, va="bottom")
    axes[3].set_ylim(0, 1.05)
    axes[4].set_ylim(0, max(groups.max(), 2) + 0.5)
    axes[4].yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    axes[-1].set_xlabel("time since first message  [s]")
    finish(fig, path, "Swarm behaviour over time", subtitle, footer)


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", help="rosbag2 directory, e.g. reynolds_bag")
    ap.add_argument("--cmd", help="command used to start the node (parsed for -p name:=value)")
    ap.add_argument("--params-yaml", help="output of `ros2 param dump /reynolds_node` (takes precedence over --cmd)")
    ap.add_argument("--robot", type=int, nargs="+", default=[0],
                    help="robot(s) for the commanded-vs-actual velocity plot (default: 0), e.g. --robot 0 1")
    ap.add_argument("--out", help="output directory (default plots/<bag name>)")
    ap.add_argument("--grid-hz", type=float, default=20.0, help="resampling rate for the swarm metrics")
    ap.add_argument("--note", default="", help="free text printed in the footer, e.g. 'map empty_10x10, circle r=0.5'")
    args = ap.parse_args()

    bag = Path(args.bag).resolve()
    out = Path(args.out) if args.out else Path("plots") / bag.name
    out.mkdir(parents=True, exist_ok=True)

    cfg = load_config(args, bag)
    print(f"Reading {bag} ...")
    cmd, odom, acc, duration = read_bag(bag)
    robots = sorted(odom)
    print(f"  {len(robots)} robots, {duration:.1f} s, accelerations logged for robots {sorted(acc) or 'none'}")
    print(f"  configuration from {cfg.source}: "
          + ", ".join(f"{k}={v}" for k, v in cfg.explicit.items()))
    if cfg.assumed:
        print("  WARNING: configuration is ASSUMED (first test run's command). Pass --cmd or --params-yaml "
              "if this bag was recorded with other settings; the figures say so in their footer.")
    if cfg.params["num_robots"] != len(robots):
        print(f"  WARNING: configuration says num_robots={cfg.params['num_robots']} but the bag has {len(robots)} robots")
    for rid in args.robot:
        if rid not in odom or rid not in cmd:
            raise SystemExit(f"robot {rid} is not in the bag (robots: {robots})")

    footer = config_footer(cfg, len(robots), args.note)
    subtitle = f"{bag.name}   ·   {duration:.1f} s   ·   {len(robots)} robots"

    print("Writing figures:")
    for rid in args.robot:
        plot_velocity(rid, cmd, odom, duration, out / f"01_velocity_robot{rid}.png", footer, subtitle)

    logged = [rid for rid in sorted(acc) if all(rule in acc[rid] for rule in RULES)]
    for rid in logged:
        plot_accelerations(acc[rid], cfg.params, rid, duration, out / f"02_accelerations_robot{rid}.png",
                           footer, subtitle)
        residual, gap = total_check(acc[rid])
        print(f"    check robot {rid}: max |total - (sep+ali+coh)| = {residual:.2e}"
              f"  (samples paired by time stamp, worst pairing gap {gap * 1000:.2f} ms)")
    if not logged:
        print("  (skipped 02: no complete set of acceleration topics found in the bag)")

    plot_trajectories(odom, logged or [robots[0]], out / "03_trajectories.png", footer, subtitle)
    grid, pos, vel = resample_swarm(odom, args.grid_hz)
    radius = cfg.params["neighbour_radius"]
    plot_metrics(grid, swarm_metrics(pos, vel, radius), radius, duration, out / "04_swarm_metrics.png",
                 footer, subtitle)

    (out / "config.json").write_text(json.dumps({
        "bag": str(bag), "duration_s": round(duration, 2), "robots_in_bag": len(robots),
        "accelerations_logged_for": logged, "parameters": cfg.params, "explicitly_set": sorted(cfg.explicit),
        "source": cfg.source, "assumed_not_recorded": cfg.assumed, "command": cfg.command, "note": args.note,
    }, indent=2))
    print(f"Done. Output in {out}")


if __name__ == "__main__":
    main()
