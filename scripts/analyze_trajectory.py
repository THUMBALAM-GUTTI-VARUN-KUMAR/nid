#!/usr/bin/env python3
"""Trajectory Analysis and Evaluation Script for NIDAR AirMouse.

Parses trajectory_output.csv from real camera or video runs, computes statistical
metrics (inlier health, tracking uptime, stationary percentage, path length),
and generates publication-quality visualization plots.

Usage:
    python scripts/analyze_trajectory.py --csv data/trajectory_output.csv --plot data/trajectory_analysis.png
"""

import argparse
import os
import sys
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt


def analyze(csv_path: str, plot_path: str):
    if not os.path.exists(csv_path):
        print(f"Error: Trajectory CSV not found at {csv_path}")
        return

    df = pd.read_csv(csv_path)
    if len(df) == 0:
        print("CSV is empty.")
        return

    print("=" * 65)
    print("      NIDAR AirMouse — Real Flight/Camera Trajectory Analysis")
    print("=" * 65)
    print(f"Dataset path         : {csv_path}")
    print(f"Total poses recorded : {len(df)}")

    # Time span
    timestamps = df["timestamp_sec"].values
    duration_sec = timestamps[-1] - timestamps[0] if len(timestamps) > 1 else 0.0
    print(f"Session Duration     : {duration_sec:.2f} seconds")

    # Status distribution
    status_counts = df["status"].value_counts()
    print("\nTracking Status Breakdown:")
    for status, count in status_counts.items():
        pct = (count / len(df)) * 100.0
        print(f"  - {status:<30} : {count:4d} frames ({pct:5.1f}%)")

    # Inliers statistics
    inliers = df["inliers"].values
    mean_inliers = np.mean(inliers)
    median_inliers = np.median(inliers)
    print(f"\nFeature Inlier Health:")
    print(f"  - Mean inliers per frame   : {mean_inliers:.1f}")
    print(f"  - Median inliers           : {median_inliers:.1f}")
    print(f"  - Min / Max inliers        : {np.min(inliers)} / {np.max(inliers)}")

    # Trajectory path length (accumulated relative distance)
    x = df["x_rel"].values
    y = df["y_rel"].values
    z = df["z_rel"].values
    dx = np.diff(x)
    dy = np.diff(y)
    dz = np.diff(z)
    step_lengths = np.sqrt(dx**2 + dy**2 + dz**2)
    total_path_rel = np.sum(step_lengths)
    print(f"\nMotion Summary:")
    print(f"  - Total Path Traveled      : {total_path_rel:.2f} (relative units)")
    print(f"  - Final Relative Position  : X={x[-1]:.2f}, Y={y[-1]:.2f}, Z={z[-1]:.2f}")
    print("=" * 65)

    # Generate Figure
    fig = plt.figure(figsize=(14, 9), facecolor="#12141c")
    plt.rcParams["text.color"] = "#e0e6ed"
    plt.rcParams["axes.labelcolor"] = "#e0e6ed"
    plt.rcParams["xtick.color"] = "#8b949e"
    plt.rcParams["ytick.color"] = "#8b949e"

    # 1. 2D Top-Down Path (X vs Z)
    ax1 = fig.add_subplot(2, 2, 1, facecolor="#181b24")
    ax1.plot(x, z, color="#00d2ff", linewidth=2.0, label="Camera Path")
    ax1.scatter([x[0]], [z[0]], color="#ffd600", s=60, zorder=5, label="Start (0,0)")
    ax1.scatter([x[-1]], [z[-1]], color="#00e676", s=60, zorder=5, label="End")
    ax1.set_title("Top-Down Trajectory (X-Z Plane)", color="#ffffff", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Lateral X (rel)")
    ax1.set_ylabel("Forward Z (rel)")
    ax1.grid(True, color="#2b3040", linestyle="--", alpha=0.7)
    ax1.legend(facecolor="#252a38", edgecolor="#2b3040", fontsize=8)

    # 2. Side View / Altitude (Z vs Y)
    ax2 = fig.add_subplot(2, 2, 2, facecolor="#181b24")
    ax2.plot(z, -y, color="#ff7b00", linewidth=2.0)  # -Y since +Y is down in camera frame
    ax2.set_title("Forward vs Elevation Profile (Z vs -Y)", color="#ffffff", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Forward Z (rel)")
    ax2.set_ylabel("Elevation -Y (rel)")
    ax2.grid(True, color="#2b3040", linestyle="--", alpha=0.7)

    # 3. Inlier Count Over Time
    ax3 = fig.add_subplot(2, 2, 3, facecolor="#181b24")
    frames = df["frame_id"].values
    ax3.plot(frames, inliers, color="#00e676", linewidth=1.5, alpha=0.9)
    ax3.axhline(mean_inliers, color="#ffd600", linestyle="--", label=f"Mean: {mean_inliers:.1f}")
    ax3.axhline(25, color="#ff3d00", linestyle=":", label="Min Threshold: 25")
    ax3.set_title("RANSAC Inliers Health per Frame", color="#ffffff", fontsize=11, fontweight="bold")
    ax3.set_xlabel("Frame ID")
    ax3.set_ylabel("Inliers Count")
    ax3.grid(True, color="#2b3040", linestyle="--", alpha=0.7)
    ax3.legend(facecolor="#252a38", edgecolor="#2b3040", fontsize=8)

    # 4. Status Breakdown Pie/Bar
    ax4 = fig.add_subplot(2, 2, 4, facecolor="#181b24")
    colors = ["#00e676", "#ffd600", "#ff7b00", "#ff3d00", "#00d2ff"]
    ax4.bar(status_counts.index, status_counts.values, color=colors[:len(status_counts)], edgecolor="#2b3040")
    ax4.set_title("Tracking Status Distribution", color="#ffffff", fontsize=11, fontweight="bold")
    ax4.set_ylabel("Frames Count")
    ax4.grid(True, axis="y", color="#2b3040", linestyle="--", alpha=0.7)
    plt.xticks(rotation=20, ha="right", fontsize=8)

    plt.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(plot_path)), exist_ok=True)
    plt.savefig(plot_path, dpi=150, facecolor=fig.get_facecolor(), edgecolor="none")
    plt.close()
    print(f"\nTrajectory analysis plot exported to: {plot_path}")


def main():
    parser = argparse.ArgumentParser(description="Analyze trajectory results")
    parser.add_argument("--csv", type=str, default="data/trajectory_output.csv", help="Input CSV path")
    parser.add_argument("--plot", type=str, default="data/trajectory_analysis.png", help="Output plot path")
    args = parser.parse_args()

    analyze(args.csv, args.plot)


if __name__ == "__main__":
    main()
