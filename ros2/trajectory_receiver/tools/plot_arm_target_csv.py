#!/usr/bin/env python3

import argparse
import csv
import pathlib

import matplotlib.pyplot as plt
import yaml


def parse_joints(text: str):
    out = []
    for token in text.split(","):
        token = token.strip()
        if not token:
            continue
        j = int(token)
        if j < 1 or j > 7:
            raise ValueError("joint indices must be in [1..7]")
        out.append(j)
    return out or [1, 2, 3, 4, 5, 6, 7]


def load_waypoints(yaml_path: pathlib.Path):
    data = yaml.safe_load(yaml_path.read_text())
    if not isinstance(data, dict):
        raise ValueError("trajectory yaml root must be mapping")
    joint_names = data.get("joint_names", [])
    points = data.get("points", [])
    if not joint_names or not points:
        raise ValueError("trajectory yaml must contain joint_names and points")

    times = []
    q = {i + 1: [] for i in range(len(joint_names))}
    dq = {i + 1: [] for i in range(len(joint_names))}
    ddq = {i + 1: [] for i in range(len(joint_names))}
    has_any_dq = False
    has_any_ddq = False

    for p in points:
        t_raw = p.get("time_from_start", 0.0)
        if isinstance(t_raw, dict):
            t = float(t_raw.get("sec", 0.0)) + float(t_raw.get("nanosec", 0.0)) * 1e-9
        else:
            t = float(t_raw)
        times.append(t)

        pos = p.get("positions", [])
        vel = p.get("velocities", [])
        acc = p.get("accelerations", [])
        for j in range(len(joint_names)):
            q[j + 1].append(float(pos[j]))
            if vel:
                dq[j + 1].append(float(vel[j]))
                has_any_dq = True
            else:
                dq[j + 1].append(0.0)
            if acc:
                ddq[j + 1].append(float(acc[j]))
                has_any_ddq = True
            else:
                ddq[j + 1].append(0.0)
    return times, q, dq, ddq, has_any_dq, has_any_ddq


def estimate_acceleration(t, dq):
    n = len(t)
    if n == 0:
        return []
    if n == 1:
        return [0.0]

    ddq = [0.0] * n

    dt0 = t[1] - t[0]
    ddq[0] = (dq[1] - dq[0]) / dt0 if dt0 > 0.0 else 0.0

    for i in range(1, n - 1):
        dt = t[i + 1] - t[i - 1]
        ddq[i] = (dq[i + 1] - dq[i - 1]) / dt if dt > 0.0 else 0.0

    dtn = t[-1] - t[-2]
    ddq[-1] = (dq[-1] - dq[-2]) / dtn if dtn > 0.0 else 0.0
    return ddq


def main():
    parser = argparse.ArgumentParser(description="Plot Arm_q_tar / Arm_dq_tar CSV from shm_arm_target_logger.")
    parser.add_argument("--csv", required=True, help="CSV file path")
    parser.add_argument("--joints", default="1,2,3,4,5,6,7", help="Joint indices to plot, e.g. 1,3,5")
    parser.add_argument("--out", default="", help="Output PNG path (default: <csv>.png)")
    parser.add_argument("--traj-yaml", default="", help="Optional trajectory yaml to overlay waypoint points")
    parser.add_argument("--with-acc", action="store_true", help="Also plot estimated acceleration (ddq)")
    parser.add_argument("--show", action="store_true", help="Show interactive window")
    args = parser.parse_args()

    csv_path = pathlib.Path(args.csv).resolve()
    if not csv_path.exists():
        raise FileNotFoundError(csv_path)

    joints = parse_joints(args.joints)
    t = []
    q = {j: [] for j in joints}
    dq = {j: [] for j in joints}
    ddq = {j: [] for j in joints}

    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t.append(float(row["t_rel_sec"]))
            for j in joints:
                q[j].append(float(row[f"q{j}"]))
                dq[j].append(float(row[f"dq{j}"]))
    if args.with_acc:
        for j in joints:
            ddq[j] = estimate_acceleration(t, dq[j])

    wp_t = []
    wp_q = {}
    wp_dq = {}
    wp_ddq = {}
    has_wp_dq = False
    has_wp_ddq = False
    if args.traj_yaml:
        traj_path = pathlib.Path(args.traj_yaml).resolve()
        wp_t, all_q, all_dq, all_ddq, has_wp_dq, has_wp_ddq = load_waypoints(traj_path)
        wp_q = {j: all_q[j] for j in joints}
        wp_dq = {j: all_dq[j] for j in joints}
        wp_ddq = {j: all_ddq[j] for j in joints}

    rows = 3 if args.with_acc else 2
    fig, axes = plt.subplots(rows, 1, figsize=(12, 10 if args.with_acc else 8), sharex=True)
    for j in joints:
        axes[0].plot(t, q[j], label=f"q{j} spline", linewidth=1.8)
        axes[1].plot(t, dq[j], label=f"dq{j} spline", linewidth=1.8)
        if args.with_acc:
            axes[2].plot(t, ddq[j], label=f"ddq{j} est", linewidth=1.8)
        if wp_t:
            axes[0].scatter(wp_t, wp_q[j], s=28, marker="o", edgecolors="black",
                            linewidths=0.6, label=f"q{j} waypoint")
            if has_wp_dq:
                axes[1].scatter(wp_t, wp_dq[j], s=28, marker="x", linewidths=1.0,
                                label=f"dq{j} waypoint")
            if args.with_acc and has_wp_ddq:
                axes[2].scatter(wp_t, wp_ddq[j], s=28, marker="^", linewidths=1.0,
                                label=f"ddq{j} waypoint")

    axes[0].set_ylabel("Position [rad]")
    axes[1].set_ylabel("Velocity [rad/s]")
    if args.with_acc:
        axes[2].set_ylabel("Acceleration [rad/s^2]")
        axes[2].set_xlabel("Time [s]")
    else:
        axes[1].set_xlabel("Time [s]")
    axes[0].grid(True, alpha=0.3)
    axes[1].grid(True, alpha=0.3)
    if args.with_acc:
        axes[2].grid(True, alpha=0.3)
    axes[0].legend(ncol=2, fontsize=9)
    axes[1].legend(ncol=2, fontsize=9)
    if args.with_acc:
        axes[2].legend(ncol=2, fontsize=9)
    fig.suptitle(f"SHM Arm Target @ 1kHz ({csv_path.name})")
    fig.tight_layout()

    out_path = pathlib.Path(args.out).resolve() if args.out else csv_path.with_suffix(".png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot: {out_path}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
