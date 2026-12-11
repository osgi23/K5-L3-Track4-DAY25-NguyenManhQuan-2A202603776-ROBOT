"""Generate analysis figures for Day 25 Robot branch from results/*.csv.

Run from inside ``src/robot/``:
    python figures/plot.py
"""
from __future__ import annotations

import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
RES_DIR = ROOT / "results"
FIG_DIR = Path(__file__).resolve().parent


def read_csv(name: str) -> list[dict]:
    with open(RES_DIR / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_phase_heatmaps() -> None:
    rows = read_csv("phase")
    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})

    def build_grid(path_source: str) -> np.ndarray:
        counts = defaultdict(int)
        for r in rows:
            if r["split"] == "tuning" and r["path_source"] == path_source:
                counts[(float(r["width"]), float(r["lookahead"]))] += int(r["success"])
        grid = np.zeros((len(widths), len(lds)), dtype=int)
        for i, w in enumerate(widths):
            for j, ld in enumerate(lds):
                grid[i, j] = counts[(w, ld)]
        return grid

    grid_center = build_grid("centerline")
    grid_astar = build_grid("astar")

    # Chosen lookahead per width (from eval rows)
    chosen = {}
    for r in rows:
        if r["split"] == "eval" and r["path_source"] == "centerline":
            chosen[float(r["width"])] = float(r["lookahead"])

    fig, axes = plt.subplots(1, 2, figsize=(12.0, 4.8), sharey=True, layout="constrained")
    panels = [
        (axes[0], grid_center, "Tâm hành lang (TN B, tuning, v_ref = 0,6 m/s)", True),
        (axes[1], grid_astar, "Đường A* làm phồng (Bonus --astar, v_ref = 0,6 m/s)", False),
    ]

    for ax, grid, title, show_boundary in panels:
        im = ax.imshow(grid, origin="lower", cmap="YlGn", vmin=0, vmax=5, aspect="auto")
        ax.set_xticks(range(len(lds)))
        ax.set_xticklabels([f"{ld:.1f}" for ld in lds])
        ax.set_yticks(range(len(widths)))
        ax.set_yticklabels([f"{w:.1f}" for w in widths])
        ax.set_xlabel("Khoảng nhìn trước l_d (m)")
        ax.set_title(title, fontsize=10.5, pad=8)

        for i in range(len(widths)):
            for j in range(len(lds)):
                val = grid[i, j]
                color = "white" if val >= 4 else "#1a1a1a"
                label = f"{val}/5"
                if show_boundary and chosen.get(widths[i]) == lds[j]:
                    label += "*"
                ax.text(j, i, label, ha="center", va="center", color=color, fontsize=9, fontweight="bold")

        if show_boundary:
            y_idx = np.linspace(0, len(widths) - 1, 50)
            w_vals = widths[0] + y_idx * (widths[-1] - widths[0]) / (len(widths) - 1)
            ld_bound = w_vals - 0.2
            x_idx = (ld_bound - lds[0]) / (lds[-1] - lds[0]) * (len(lds) - 1)
            mask = (x_idx >= -0.4) & (x_idx <= len(lds) - 0.6)
            ax.plot(x_idx[mask], y_idx[mask], "--", color="#c83538", linewidth=2.2, label="Ranh giới l_d = W - 0,2 m")
            ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.15), fontsize=8.5, frameon=True)

    axes[0].set_ylabel("Bề rộng hành lang W (m)")
    cbar = fig.colorbar(im, ax=axes, shrink=0.92, pad=0.02)
    cbar.set_label("Số lượt tới đích trên 5 seed tuning")
    fig.suptitle("Bản đồ pha tới đích theo bề rộng hành lang W và look-ahead l_d (* = l_d được chọn)", fontsize=11.5)
    fig.savefig(FIG_DIR / "phase_heatmap.png", dpi=150, bbox_inches="tight")
    plt.close(fig)


def plot_matrix_and_noise() -> None:
    m_rows = [r for r in read_csv("matrix") if r["split"] == "tuning"]
    n_rows = read_csv("noise")

    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    p_labels = ["A*", "A* + mượt", "RRT*", "RRT* + mượt"]
    lds = [0.3, 0.6, 1.0]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.5))

    # Left panel: TN A min_clearance (min over 5 seeds) and success count
    x = np.arange(len(planners))
    width = 0.25
    colors = ["#2f8f5b", "#2e548a", "#c83538"]
    for idx_ld, (ld, col) in enumerate(zip(lds, colors)):
        mins = []
        succs = []
        for p in planners:
            grp = [r for r in m_rows if r["planner"] == p and float(r["lookahead"]) == ld]
            mins.append(min(float(r["min_clearance"]) for r in grp))
            succs.append(sum(int(r["success"]) for r in grp))
        bars = ax1.bar(x + (idx_ld - 1) * width, mins, width, label=f"l_d = {ld:.1f} m", color=col, alpha=0.9)
        for b, s in zip(bars, succs):
            y_pos = b.get_height()
            offset = 0.003 if y_pos >= 0 else -0.008
            ax1.text(b.get_x() + b.get_width() / 2, y_pos + offset, f"{s}/5",
                     ha="center", va="bottom" if y_pos >= 0 else "top", fontsize=8, fontweight="bold")

    ax1.axhline(0.0, color="black", linewidth=1.0, linestyle="-", label="Ngưỡng va chạm (0 m)")
    ax1.axhline(0.05, color="#667085", linewidth=1.0, linestyle="--", label="Biên phồng (0,05 m)")
    ax1.set_xticks(x)
    ax1.set_xticklabels(p_labels)
    ax1.set_ylabel("Khoảng hở nhỏ nhất min_clearance (m)")
    ax1.set_title("TN A: Khoảng hở nhỏ nhất & số lượt tới đích (v_ref = 0,6 m/s)", fontsize=10)
    ax1.set_ylim(-0.022, 0.098)
    ax1.legend(fontsize=8, loc="upper right", ncol=2, framealpha=0.95)
    ax1.grid(axis="y", linestyle=":", alpha=0.5)

    # Right panel: Bonus noise sweep (success rate and mean map_hits)
    noises = sorted({float(r["noise_std"]) for r in n_rows})
    succ_rates = []
    mean_hits = []
    for sd in noises:
        grp = [r for r in n_rows if float(r["noise_std"]) == sd]
        succ_rates.append(sum(int(r["success"]) for r in grp))
        mean_hits.append(float(np.mean([int(r["map_hits"]) for r in grp])))

    x2 = np.arange(len(noises))
    bars2 = ax2.bar(x2, succ_rates, width=0.45, color="#2e548a", alpha=0.85, label="Số lượt tới đích (/5)")
    ax2.axhline(5.0, color="#2f8f5b", linestyle="--", linewidth=1.3, label="TN A có bản đồ (A*, l_d = 0,6 m: 5/5)")
    for b, s in zip(bars2, succ_rates):
        ax2.text(b.get_x() + b.get_width() / 2, s + 0.12, f"{s}/5", ha="center", va="bottom", fontsize=9, fontweight="bold")
    ax2.set_xticks(x2)
    ax2.set_xticklabels([f"{sd:.2f}" for sd in noises])
    ax2.set_xlabel("Độ lệch chuẩn nhiễu LiDAR noise_std (m)")
    ax2.set_ylabel("Số lượt tới đích trên 5 seed tuning")
    ax2.set_ylim(0, 6.0)
    ax2.set_title("Bonus: Bản đồ tự dựng + lập lại kế hoạch (l_d = 0,6 m, v_ref = 0,6 m/s)", fontsize=10)
    ax2.grid(axis="y", linestyle=":", alpha=0.5)

    ax2_r = ax2.twinx()
    ax2_r.plot(x2, mean_hits, "o-", color="#c83538", linewidth=2.0, markersize=6, label="Số ô map_hits TB")
    ax2_r.set_ylabel("Số ô map_hits trung bình (ô)", color="#c83538")
    ax2_r.tick_params(axis="y", labelcolor="#c83538")
    ax2_r.set_ylim(0, max(mean_hits) * 1.25)

    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_r.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="lower right", fontsize=8, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "matrix_and_noise.png", dpi=150, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    plot_phase_heatmaps()
    plot_matrix_and_noise()
    for p in sorted(FIG_DIR.glob("*.png")):
        print(f"Saved {p.name}: {p.stat().st_size / 1024:.1f} KB")
