import csv
import glob
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, "scripts")
from analyze_bags import analyze

OUT = "docs/media"
SURFACE, INK, INK_2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e6e5e1"
BLUE, ORANGE, GREY = "#2a78d6", "#eb6834", "#b8b7b1"

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": GRID, "axes.labelcolor": INK_2, "xtick.color": INK_2, "ytick.color": INK_2,
    "text.color": INK, "font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
})


def last_bag(root: str, name: str) -> str:
    return sorted(glob.glob(f"{root}/{name}_2*"))[-1]


def fusion_by_distance():
    rows = [r for r in csv.DictReader(open("benchmarks/fusion_offline.csv")) if r["gap_bin_m"] != "5-60"]
    bins = sorted({r["gap_bin_m"] for r in rows}, key=lambda b: int(b.split("-")[0]))
    rate = lambda prefix: [float(next(r["fused_rate"] for r in rows if r["variant"].startswith(prefix) and r["gap_bin_m"] == b)) * 100 for b in bins]
    before, after = rate("A "), rate("H ")
    x, w = np.arange(len(bins)), 0.38
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    ax.bar(x - w / 2 - 0.01, before, w, color=ORANGE, label="Before: shrunk box, median of at least 3 points")
    ax.bar(x + w / 2 + 0.01, after, w, color=BLUE, label="After: full box, nearest return of at least 2 points")
    for i in (3, 4):
        ax.text(x[i] - w / 2, before[i] + 2, f"{before[i]:.0f}%", ha="center", color=INK, fontsize=10)
        ax.text(x[i] + w / 2, after[i] + 2, f"{after[i]:.0f}%", ha="center", color=INK, fontsize=10)
    ax.set_xticks(x, [f"{b.replace('-', ' to ')} m" for b in bins])
    ax.set_ylim(0, 138)
    ax.set_yticks(range(0, 101, 20))
    ax.set_ylabel("Frames where fusion produced a range")
    ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter())
    ax.set_xlabel("True distance to the target")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", frameon=False, fontsize=10)
    ax.set_title("Fusion kept losing the target beyond 25 m, and the fix recovered it", loc="left", fontsize=12.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/fusion_by_distance.png", dpi=160)


def detector_tradeoff():
    rows = list(csv.DictReader(open("benchmarks/detector_benchmark.csv")))
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    for r in rows:
        name = f"{r['model'].replace('.pt', '')} @ {r['imgsz']}"
        x, y = float(r["ms_mean"]), float(r["first_m_conf0.4"])
        if name == "yolov8n @ 640":
            ax.scatter(x, y, s=90, color=ORANGE, zorder=3, edgecolor=SURFACE, linewidth=1.5)
            ax.annotate("YOLOv8n at 640 px\nwhere I started", (x, y), (x + 1.4, y - 5), color=INK, fontsize=10)
        elif name == "yolo11s @ 960":
            ax.scatter(x, y, s=90, color=BLUE, zorder=3, edgecolor=SURFACE, linewidth=1.5)
            ax.annotate("YOLO11s at 960 px\nwhat I chose", (x, y), (x + 0.8, y + 1.5), color=INK, fontsize=10)
        else:
            ax.scatter(x, y, s=60, color=GREY, zorder=2, edgecolor=SURFACE, linewidth=1.5)
            ax.annotate(name.replace("yolo", "").replace(" @ ", " @ "), (x, y), (x + 0.35, y - 2.2), color=MUTED, fontsize=8.5)
    ax.scatter([], [], s=60, color=GREY, label="Other models tested")
    ax.set_xlabel("Inference time per frame (ms, RTX 4050 Laptop)")
    ax.set_ylabel("Distance where the car is first detected (m)")
    ax.set_xlim(3, 23)
    ax.set_ylim(28, 82)
    ax.legend(loc="lower right", frameon=False, fontsize=10)
    ax.set_title("A bigger model and a bigger input paid off for a few extra milliseconds", loc="left", fontsize=12.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/detector_tradeoff.png", dpi=160)


def read_run(bag_dir: str) -> dict:
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_dir, storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    names = {"/ego/odom": "speed", "/ground_truth/gap": "gap", "/aeb/brake_cmd": "brake"}
    t0, series = None, {name: [] for name in names.values()}
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in names:
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == "/ego/odom":
            t0 = t0 or t
        if t0 is None:
            continue
        value = msg.twist.twist.linear.x * 3.6 if topic == "/ego/odom" else msg.data
        series[names[topic]].append(((t - t0) * 1e-9, value))
    return {name: np.array(values) for name, values in series.items()}


def timelines():
    runs = {"CCRs_50": ("Stationary target, ego at 50 km/h", (2.0, 6.4)),
            "CCRb_50_d6": ("Lead car brakes hard at 6 m/s2, 12 m gap", (0.0, 3.6))}
    fig, axes = plt.subplots(3, 2, figsize=(11, 7.4))
    for col, (name, (title, (lo, hi))) in enumerate(runs.items()):
        s = read_run(last_bag("bags", name))
        brake = s["brake"]
        start = brake[brake[:, 1] > 0][0, 0]
        panels = [("Ego speed (km/h)", s["speed"], (0, 56)), ("Gap to target (m)", s["gap"], (0, 85 if name == "CCRs_50" else 14)),
                  ("Brake command", brake, (0, 1.1))]
        for row, (label, data, ylim) in enumerate(panels):
            ax = axes[row, col]
            keep = (data[:, 0] >= lo) & (data[:, 0] <= hi)
            ax.plot(data[keep, 0], data[keep, 1], color=BLUE, linewidth=2)
            ax.axvline(start, color=ORANGE, linewidth=1.5, linestyle="--")
            ax.set_xlim(lo, hi)
            ax.set_ylim(*ylim)
            ax.set_ylabel(label)
            if row == 0:
                ax.set_title(title, loc="left", fontsize=11.5, color=INK)
                ax.text(start + 0.04, ylim[1] * 0.9, "AEB starts braking", color=INK, fontsize=9.5)
            if row == 2:
                ax.set_xlabel("Time since the run started (s)")
        if name == "CCRb_50_d6":
            axes[0, col].annotate("impact at 25 km/h", (3.45, 25), (2.15, 6), color=INK, fontsize=9.5,
                                  arrowprops=dict(arrowstyle="-", color=MUTED))
            axes[1, col].axvline(1.0, color=GREY, linewidth=1.5, linestyle=":")
            axes[1, col].text(0.96, 12.3, "lead car starts braking", color=INK, fontsize=9.5, ha="right")
        else:
            axes[2, col].text(6.35, 0.55, "brake held\nafter the stop", color=INK, fontsize=9.5, ha="right")
            axes[0, col].annotate("stopped 11.7 m short", (5.9, 0), (4.55, 14), color=INK, fontsize=9.5,
                                  arrowprops=dict(arrowstyle="-", color=MUTED))
    fig.suptitle("Two runs through the same controller", x=0.01, ha="left", fontsize=13, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/timelines.png", dpi=160)


def stop_gaps():
    names = ["CCRs_20", "CCRs_30", "CCRs_40", "CCRs_50", "CCRm_50_20", "CCRb_50_d2"]
    labels = ["Stationary 20 km/h", "Stationary 30 km/h", "Stationary 40 km/h", "Stationary 50 km/h", "Slow lead, 50 vs 20 km/h", "Braking lead, 2 m/s2"]
    before = [analyze(last_bag("bags_v7", n))["min_gap_m"] for n in names]
    after = [analyze(last_bag("bags", n))["min_gap_m"] for n in names]
    y, h = np.arange(len(names))[::-1], 0.36
    fig, ax = plt.subplots(figsize=(8.5, 4.8))
    ax.barh(y + h / 2 + 0.01, before, h, color=ORANGE, label="Before the controller fixes")
    ax.barh(y - h / 2 - 0.01, after, h, color=BLUE, label="After")
    for yy, b, a in zip(y, before, after):
        ax.text(b + 0.3, yy + h / 2 + 0.01, f"{b:.1f} m", va="center", fontsize=9.5, color=INK_2)
        ax.text(a + 0.3, yy - h / 2 - 0.01, f"{a:.1f} m", va="center", fontsize=9.5, color=INK)
    ax.set_yticks(y, labels)
    ax.set_xlim(0, 25)
    ax.set_xlabel("Distance left to the target when the car stopped")
    ax.grid(axis="y", visible=False)
    ax.legend(loc="upper right", frameon=False, fontsize=10)
    ax.set_title("Moving and braking leads stopped much closer after the fixes", loc="left", fontsize=12.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/stop_gaps.png", dpi=160)


def regression_gaps():
    runs = json.load(open("docs/regression_summary.json"))["runs"]
    names = ["CCRs_20", "CCRs_30", "CCRs_40", "CCRs_50", "CCRm_50_20", "CCRb_50_d2", "CCRb_50_d6"]
    labels = ["Stationary\n20 km/h", "Stationary\n30 km/h", "Stationary\n40 km/h", "Stationary\n50 km/h", "Slow lead\n50 vs 20", "Braking lead\n2 m/s2", "Braking lead\n6 m/s2"]
    rng = np.random.default_rng(0)
    fig, ax = plt.subplots(figsize=(9.5, 5.2))
    for x, name in enumerate(names):
        mine = [r for r in runs if r["scenario"] == name]
        passed = [r["min_gap_m"] for r in mine if r["result"] == "PASS"]
        hit = [r for r in mine if r["result"] == "COLLISION"]
        ax.scatter(x + rng.uniform(-0.13, 0.13, len(passed)), passed, s=46, color=BLUE, zorder=3, edgecolor=SURFACE, linewidth=1)
        if len(passed) > 1:
            ax.hlines(np.mean(passed), x - 0.28, x + 0.28, color=INK_2, linewidth=1.6, zorder=2)
        ax.scatter(x + rng.uniform(-0.13, 0.13, len(hit)), [0.0] * len(hit), s=58, color=ORANGE, marker="D", zorder=3, edgecolor=SURFACE, linewidth=1)
        if hit:
            worst = max(r["impact_kmh"] for r in hit)
            ax.text(x, -0.7, f"{len(hit)} of {len(mine)} hit\nup to {worst:.0f} km/h", ha="center", va="top", fontsize=9, color=INK)
    ax.scatter([], [], s=46, color=BLUE, label="Stopped (each dot is one run)")
    ax.scatter([], [], s=58, color=ORANGE, marker="D", label="Collision")
    ax.plot([], [], color=INK_2, linewidth=1.6, label="Mean of the stopped runs")
    ax.set_xticks(range(len(names)), labels)
    ax.set_ylim(-3.2, 9)
    ax.set_yticks(range(0, 10, 3))
    ax.set_ylabel("Distance left to the target (m)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False, fontsize=9.5, ncol=3)
    ax.set_title("Thirty varied runs per scenario: stopping distance and the runs that failed", loc="left", fontsize=12.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/regression_gaps.png", dpi=160)


def sweep_load():
    rmws = [("fastrtps", "Fast DDS\nshared memory"), ("fastrtps_udp", "Fast DDS\nUDP only"), ("cyclonedds", "Cyclone DDS"), ("zenoh", "Zenoh")]
    profiles = [("be1", "1"), ("be5", "5"), ("rel1", "1"), ("rel10", "10")]
    sweep = json.load(open("docs/sweep_load16_summary.json"))
    fig, axes = plt.subplots(2, 4, figsize=(11, 6.2), sharey=True)
    for col, (rmw, label) in enumerate(rmws):
        for row, measure in enumerate(("delivered", "passed")):
            ax = axes[row, col]
            for x, (qos, _) in enumerate(profiles):
                runs = sweep[f"{rmw}_{qos}_load16"]
                value = (np.mean([r["objects_received"] / r["frames_sent"] for r in runs]) if measure == "delivered"
                         else np.mean([r["result"] == "PASS" for r in runs])) * 100
                ax.bar(x, value, 0.62, color=ORANGE if qos.startswith("be") else BLUE)
            ax.set_xticks(range(4), [d for _, d in profiles])
            ax.set_ylim(0, 100)
            ax.set_yticks([0, 50, 100])
            ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter())
            ax.grid(axis="x", visible=False)
            if row == 0:
                ax.set_title(label, fontsize=11, color=INK)
            if col == 0:
                ax.set_ylabel("Detections delivered" if row == 0 else "Runs without a collision")
            if row == 1:
                ax.set_xlabel("queue depth", fontsize=9.5)
    fig.legend(handles=[matplotlib.patches.Patch(color=ORANGE, label="Best effort"), matplotlib.patches.Patch(color=BLUE, label="Reliable")],
               loc="lower center", ncol=2, frameon=False, fontsize=10)
    fig.suptitle("With every core busy, Fast DDS best effort drops most detections and Cyclone and Zenoh do not", x=0.01, ha="left", fontsize=12.5, color=INK)
    fig.tight_layout(rect=(0, 0.05, 1, 0.96))
    fig.savefig(f"{OUT}/sweep_load.png", dpi=160)


def only_bag(run_dir: str) -> str:
    return str(next(Path(run_dir).iterdir()))


def release_fix():
    runs = {"Before: the brake was let go while the car still rolled": "bags_flat/CCRs_50_flat-5",
            "After: the brake is held until the stop": "bags_fix_flat/CCRs_50_flat-5"}
    fig, axes = plt.subplots(3, 2, figsize=(11, 7.4), sharex="col")
    for col, (title, run_dir) in enumerate(runs.items()):
        s = read_run(only_bag(run_dir))
        start = s["brake"][s["brake"][:, 1] > 0][0, 0]
        panels = [("Ego speed (km/h)", s["speed"], (0, 56)), ("Gap to the stopped car (m)", s["gap"], (0, 40)),
                  ("Brake command", s["brake"], (0, 1.1))]
        for row, (label, data, ylim) in enumerate(panels):
            ax = axes[row, col]
            ax.plot(data[:, 0] - start, data[:, 1], color=BLUE, linewidth=2)
            ax.axvline(0, color=ORANGE, linewidth=1.5, linestyle="--")
            ax.set_xlim(-0.5, 7.5)
            ax.set_ylim(*ylim)
            ax.set_ylabel(label)
            if row == 0:
                ax.set_title(title, loc="left", fontsize=11.5, color=INK)
            if row == 2:
                ax.set_xlabel("Time since the first brake (s)")
        note = "released, then braked again" if col == 0 else "held at the stop"
        axes[2, col].text(7.4, 0.4, note, color=INK, fontsize=9.5, ha="right")
        stop_gap = s["gap"][-1, 1]
        axes[1, col].annotate(f"{stop_gap:.1f} m left at the end", (s["gap"][-1, 0] - start, stop_gap), (3.4, 30), color=INK,
                              fontsize=9.5, arrowprops=dict(arrowstyle="-", color=MUTED))
    fig.suptitle("A stopped car ahead on level road, ego at 50 km/h", x=0.01, ha="left", fontsize=13, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/release_fix.png", dpi=160)


def first_brakes():
    rows = list(csv.DictReader(open("benchmarks/level_first_brakes.csv")))
    scenes = [("CCRs_40_flat", "Stopped car, 40 km/h", (26.2, 28.7)), ("CCRs_50_flat", "Stopped car, 50 km/h", (39.3, 42.5)),
              ("CCRb_50_d2_flat", "Lead braking at 2 m/s2", (26.7, 28.9))]
    configs = [("old", "Old map\nand limit"), ("pedal_map", "New pedal\nmap only"), ("limit_4.05", "Limit\n4.05"),
               ("road_cut", "Plus road\ncut"), ("young_cap", "Plus young\ntrack cap")]
    rng = np.random.default_rng(0)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.8))
    for ax, (scene, title, (lo, hi)) in zip(axes, scenes):
        ax.axhspan(lo, hi, color=GREY, alpha=0.35, linewidth=0)
        for x, (config, _) in enumerate(configs):
            gaps = np.array([float(r["first_brake_gap_m"]) for r in rows if r["scene"] == scene and r["config"] == config])
            early = gaps > hi
            ax.scatter(x + rng.uniform(-0.18, 0.18, len(gaps)), gaps, s=30, zorder=3, edgecolor=SURFACE, linewidth=0.8,
                       color=[ORANGE if e else BLUE for e in early])
            ax.text(x, 1.0, f"{early.sum()} of {len(gaps)}", transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                    fontsize=9.5, color=INK if early.sum() else INK_2)
        ax.set_xticks(range(len(configs)), [c for _, c in configs], fontsize=9)
        ax.set_title(title, loc="left", fontsize=11.5, color=INK, pad=22)
        ax.grid(axis="x", visible=False)
        ax.set_ylabel("Gap at the first brake (m)")
    fig.suptitle("Grey band: where a perfectly measured controller brakes. Orange: braked earlier than that, counted above each column",
                 x=0.01, ha="left", fontsize=12.5, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(f"{OUT}/first_brakes.png", dpi=160)


def path_selection():
    radius_m = 150.0
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(14, 5.2), gridspec_kw=dict(width_ratios=[1.25, 1]))

    def arc_xy(offset_m: float, angles_rad: np.ndarray) -> np.ndarray:
        return np.c_[(radius_m + offset_m) * np.sin(angles_rad), radius_m - (radius_m + offset_m) * np.cos(angles_rad)]

    def car(arc_m: float, offset_m: float, color: str):
        angle_rad = arc_m / radius_m
        centre = arc_xy(offset_m, np.array([angle_rad]))[0]
        corners = np.array([[-2.25, -0.9], [2.25, -0.9], [2.25, 0.9], [-2.25, 0.9]])
        rot = np.array([[np.cos(angle_rad), -np.sin(angle_rad)], [np.sin(angle_rad), np.cos(angle_rad)]])
        ax.add_patch(plt.Polygon(corners @ rot.T + centre, color=color, zorder=4))
        return centre

    angles = np.linspace(0, 64 / radius_m, 60)
    ax.fill(np.r_[arc_xy(1.5, angles)[:, 0], arc_xy(-1.5, angles)[::-1, 0]], np.r_[arc_xy(1.5, angles)[:, 1], arc_xy(-1.5, angles)[::-1, 1]],
            color=BLUE, alpha=0.28, linewidth=0, label="Path predicted from yaw rate, 1.5 m each side")
    ax.fill([0, 64, 64, 0], [-1.5, -1.5, 1.5, 1.5], facecolor="none", edgecolor=ORANGE, hatch="///", linewidth=0, alpha=0.8,
            label="Straight strip it replaces")
    in_lane = car(50.0, 0.0, BLUE)
    next_lane = car(40.0, 3.5, ORANGE)
    ax.annotate("Parked car in the lane\nTrue threat. Off the straight strip by 8 to 13 m\nwhen first seen, on the path from the start",
                in_lane + np.array([0.5, 1.6]), xytext=(3, 8.2), fontsize=9.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK_2))
    ax.annotate("Parked car in the next lane\nNo threat. Inside the straight strip from 35 m,\n2.6 m clear of the predicted path",
                next_lane + np.array([0, -1.2]), xytext=(17, -6.8), fontsize=9.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK_2))
    ax.plot([0], [0], marker=">", color=INK, markersize=9, zorder=5)
    ax.text(0.8, 1.6, "ego", fontsize=9.5, color=INK_2)
    ax.set_aspect("equal")
    ax.set_xlim(-1, 66)
    ax.set_ylim(-8.5, 18)
    ax.set_xlabel("Metres ahead")
    ax.set_ylabel("Metres to the left")
    ax.legend(loc="upper left", frameon=False, fontsize=9.5)
    ax.set_title("A 150 m bend seen from above", loc="left", fontsize=11.5, color=INK)

    rows = list(csv.DictReader(open("benchmarks/path_replay.csv")))
    scales = [float(k.rsplit("_", 1)[1]) for k in rows[0] if k.startswith("first_brake_m_scale_")]
    col = lambda s: f"first_brake_m_scale_{s}"
    val = lambda r, s: float(r[col(s)]) if r[col(s)] != "" else np.nan
    stops = [r for r in rows if r["scene"].startswith("CURVE")]
    quiet = [r for r in rows if r["scene"].startswith("FP")]
    plot_scales = [s for s in scales if s > 0.5]
    false_brakes = [sum(not np.isnan(val(r, s)) for r in quiet) for s in plot_scales]
    lost = [sum(np.isnan(val(r, s)) or abs(val(r, s) - val(r, 1.0)) > 3.0 for r in stops) for s in plot_scales]
    ax2.axvspan(0.97, 1.03, color=GREY, alpha=0.4, linewidth=0)
    ax2.text(1.0, 39, "simulated\nyaw rate\nspread", ha="center", va="top", fontsize=9, color=INK_2)
    ax2.plot(plot_scales, false_brakes, marker="o", color=ORANGE, linewidth=2.2, label="False brakes in the next lane scenes (of 40 runs)")
    ax2.plot(plot_scales, lost, marker="s", color=BLUE, linewidth=2.2, label="Parked car runs with no brake or one over 3 m late (of 40)")
    ax2.set_xlabel("Curvature given to the selection, relative to the true one")
    ax2.set_ylabel("Runs")
    ax2.set_ylim(-1, 40)
    ax2.legend(loc="center right", frameon=False, fontsize=9.5)
    ax2.set_title("Replaying 80 recorded runs with the curvature scaled", loc="left", fontsize=11.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/path_selection.png", dpi=160)


def detector_recall():
    cam = list(csv.DictReader(open("benchmarks/detector_recall.csv")))
    lid = list(csv.DictReader(open("benchmarks/lidar_cluster_recall.csv")))
    panels = [("Child crossing at 30 km/h, clear", "child_clear_30", "child_30", 16.6),
              ("Stopped car at 50 km/h, fog", "car_fog", "car_fog_50", 35.1)]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4), sharey=True)
    for ax, (title, cam_group, lid_group, need_m) in zip(axes, panels):
        rows = [r for r in cam if r["group"] == cam_group and float(r["gap_lo_m"]) < 60]
        x_m = np.array([float(r["gap_lo_m"]) + 2.5 for r in rows])
        ax.axvspan(need_m, need_m + 10, color=GREY, alpha=0.35, linewidth=0)
        ax.plot(x_m, [float(r["recall_2d"]) for r in rows], color=BLUE, marker="o", markersize=4, label="Camera box")
        ax.plot(x_m, [float(r["recall_fused"]) for r in rows], color=INK_2, marker="o", markersize=4, linestyle="--",
                label="Camera plus LiDAR, as before")
        lrows = [r for r in lid if r["group"] == lid_group and 5 <= float(r["gap_lo_m"]) < 60]
        ax.plot([float(r["gap_lo_m"]) + 2.5 for r in lrows], [float(r["recall_lidar_clusters"]) for r in lrows],
                color=ORANGE, marker="o", markersize=4, label="LiDAR clusters")
        ax.set_title(title, loc="left", fontsize=11.5, color=INK)
        ax.set_xlabel("True gap to the object (m)")
        ax.set_xlim(5, 60)
        ax.set_ylim(-0.02, 1.05)
        ax.text(need_m + 5, 0.03, "range where\nbraking must start", ha="center", fontsize=9, color=INK_2)
    axes[0].set_ylabel("Share of frames with the object")
    axes[0].legend(loc="upper right", frameon=False, fontsize=9.5)
    fig.tight_layout()
    fig.savefig(f"{OUT}/detector_recall.png", dpi=160)


def brake_map():
    pedal = np.linspace(0.0, 1.0, 50)
    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    ax.plot(pedal, np.minimum(0.67 + 3.83 * pedal, 4.5), color=GREY, linewidth=2.4, linestyle="--", label="Old map: 0.67 + 3.83 x pedal, fitted mostly uphill")
    ax.plot(pedal, 0.03 + 4.02 * pedal, color=BLUE, linewidth=2.4, label="New map: 0.03 + 4.02 x pedal, level road")
    for road, color, label in (("hill", ORANGE, "Measured on the hill (2.5 to 6 percent)"), ("level", BLUE, "Measured on level road")):
        rows = [r for r in csv.DictReader(open(f"benchmarks/brake_map_{road}.csv"))
                if float(r["band_lo_mps"]) >= 2.0 and r["decel_mps2"] != "nan"]
        pedals = sorted({float(r["pedal"]) for r in rows})
        decel = [np.median([float(r["decel_mps2"]) for r in rows if float(r["pedal"]) == q]) for q in pedals]
        ax.scatter(pedals, decel, s=52, color=color, edgecolor=SURFACE, linewidth=1, zorder=3, label=label)
    ax.annotate("", (0.69, 2.8), (0.69, 0.67 + 3.83 * 0.69), arrowprops=dict(arrowstyle="<->", color=INK_2))
    ax.text(0.72, 1.7, "the old map asked for 3.3 m/s2\nand the level road gave 2.8", color=INK, fontsize=10)
    ax.text(0.99, 0.3, "full pedal: 4.05 m/s2 on level road, 4.41 on the hill", color=INK_2, fontsize=9.5, ha="right")
    ax.set_xlim(0, 1.02)
    ax.set_ylim(0, 5)
    ax.set_xlabel("Brake pedal")
    ax.set_ylabel("Deceleration (m/s2)")
    ax.legend(loc="upper left", frameon=False, fontsize=9.5)
    ax.set_title("The old brake map described the car on a hill, not on level road", loc="left", fontsize=12.5, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/brake_map.png", dpi=160)


def ground_points():
    err = list(csv.DictReader(open("benchmarks/ground_replay.csv")))
    pts = list(csv.DictReader(open("benchmarks/ground_box_points.csv")))
    runs = [("stopped", "Stopped car at 50 km/h, first sight"), ("braking", "Lead car braking at 2 m/s2")]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.6))
    for col, (run, title) in enumerate(runs):
        rows = [r for r in err if r["run"] == run]
        gap = np.array([float(r["true_gap_m"]) for r in rows])
        all_m = np.array([float(r["range_all_points_m"]) for r in rows]) - gap
        cut_m = np.array([float(r["range_road_cut_m"]) for r in rows]) - gap
        ax = axes[0, col]
        ax.axhline(0, color=GREY, linewidth=1)
        ax.scatter(gap, all_m, s=24, color=ORANGE, label="All LiDAR points in the box", zorder=3)
        ax.scatter(gap, cut_m, s=14, color=BLUE, label="Points above 0.2 m from the road", zorder=4)
        ax.set_xlim(gap.max() + 1, gap.min() - 1)
        ax.set_ylim(-2.5, 8)
        ax.set_xlabel("True gap (m)")
        ax.set_ylabel("Measured range minus true gap (m)")
        ax.set_title(title, loc="left", fontsize=11.5, color=INK)
        if col == 0:
            ax.legend(loc="upper left", frameon=False, fontsize=9.5)
        box = [r for r in pts if r["run"] == run]
        ax = axes[1, col]
        if box:
            x = np.array([float(r["x_from_bumper_m"]) for r in box])
            z = np.array([float(r["z_lidar_m"]) for r in box])
            road = z <= -1.6
            ax.scatter(x[road], z[road], s=30, color=ORANGE, zorder=3, label="Ignored: road level and below")
            ax.scatter(x[~road], z[~road], s=30, color=BLUE, zorder=3, label="Kept: the car")
            ax.axhline(-1.6, color=INK_2, linewidth=1.2, linestyle="--")
            ax.axhline(-1.8, color=GREY, linewidth=1)
            ax.text(x.min(), -1.57, "cut", color=INK_2, fontsize=9, va="bottom")
            ax.text(x.min(), -1.83, "road surface", color=MUTED, fontsize=9, va="top")
            ax.axvline(float(box[0]["true_gap_m"]), color=MUTED, linewidth=1, linestyle=":")
            ax.text(float(box[0]["true_gap_m"]), -0.35, " true rear of the car", color=MUTED, fontsize=9, ha="left" if road.all() else "right")
            if road.all():
                ax.text(x.mean(), -0.9, "only road returns in the box:\nno car points, so no range", color=INK, fontsize=9.5, ha="center")
            ax.set_ylim(-2.0, 0.4)
        ax.set_xlabel("Distance ahead of the bumper (m)")
        ax.set_ylabel("Height in the LiDAR frame (m)")
        ax.set_title("Side view of the box returns, worst frame", loc="left", fontsize=10.5, color=INK_2)
        ax.legend(loc="upper right", frameon=False, fontsize=9.5)
    fig.suptitle("Road returns inside the camera box gave ranges that were too short or too long", x=0.01, ha="left", fontsize=13, color=INK)
    fig.tight_layout()
    fig.savefig(f"{OUT}/ground_points.png", dpi=160)


if __name__ == "__main__":
    everything = dict(fusion_by_distance=fusion_by_distance, detector_tradeoff=detector_tradeoff, timelines=timelines,
                      stop_gaps=stop_gaps, regression_gaps=regression_gaps, sweep_load=sweep_load)
    # the recent charts need only the committed benchmarks and the level road runs, so they are picked by name
    recent = dict(release_fix=release_fix, first_brakes=first_brakes, brake_map=brake_map, ground_points=ground_points,
                  path_selection=path_selection, detector_recall=detector_recall)
    for name in sys.argv[1:] or everything:
        {**everything, **recent}[name]()
        print("wrote", name)
