#!/usr/bin/env python3
"""Render recorded algebra evidence; no physical performance inference."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def main():
    output = Path(__file__).resolve().parent / "results"
    data = json.loads((output / "study.json").read_text())
    fig, axes = plt.subplots(1, 3, figsize=(15.2, 5.1), gridspec_kw={"width_ratios": [1.1, 1., 1.3]})
    fig.patch.set_facecolor("#f5f7fa")
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.2, zorder=0)
        ax.set_axisbelow(True)
    rank = data["single_failure_ranks"]
    x = np.arange(7)
    axes[0].bar(x, rank, color=["#cd5c5c" if r < 6 else "#167d9a" for r in rank], zorder=2)
    axes[0].set_xticks(x, ["01", "03", "04", "07", "53", "54", "61"])
    axes[0].set_ylim(0, 6.8)
    axes[0].set_yticks(range(7))
    axes[0].set_ylabel("Instantaneous wrench rank")
    axes[0].set_xlabel("Removed motor part ID")
    axes[0].set_title("One failed thruster", weight="bold", pad=12)
    for i, r in enumerate(rank):
        axes[0].text(i, r + .14, str(r), ha="center", weight="bold")
    worst = data["board_proposals"]["pr39"]["largest_scale_gap"]
    values = [worst["native"]["scale_translation"], worst["oracle_scale"]]
    axes[1].bar([0, 1], values, color=["#df9250", "#167d9a"], width=.65, zorder=2)
    axes[1].set_xticks([0, 1], ["PR #39", "LP optimum"])
    axes[1].set_ylabel("Retained uniform wrench scale")
    axes[1].set_ylim(0, .8)
    axes[1].set_title("One matched objective", weight="bold", pad=12)
    for i, v in enumerate(values):
        axes[1].text(i, v + .025, f"{v:.6f}", ha="center", weight="bold")
    axes[1].text(.5, -.23, "PR #84 matched LP across 729 cases\nmaximum shortfall < 8 × 10⁻⁸",
                 transform=axes[1].transAxes, ha="center", fontsize=10)
    corner = data["corners"]["worst"]
    axes[2].bar(x - .19, corner["minimum_norm_u"], width=.36, color="#df9250", label="Minimum norm")
    axes[2].bar(x + .19, corner["bounded_u"], width=.36, color="#167d9a", label="Bounded solution")
    for limit in (-1., 1.):
        axes[2].axhline(limit, color="#823e3e", linestyle="--", linewidth=1.2)
    axes[2].set_xticks(x, ["01", "03", "04", "07", "53", "54", "61"])
    axes[2].set_xlabel("Motor part ID")
    axes[2].set_ylabel("Declared reference-force fraction")
    axes[2].set_title("A feasible wrench needs redistribution", weight="bold", pad=12)
    axes[2].legend(loc="lower center", bbox_to_anchor=(.5, -.32), frameon=False, ncol=2)
    fig.suptitle("Final seven-thruster CAD: allocation evidence", fontsize=19, weight="bold", y=.97)
    fig.text(.5, .02, "Offline geometry only • arbitrary CAD-positive forces • bounds ±1 are a test normalization • no measured thrust or dynamics",
             ha="center", fontsize=10, color="#424d59")
    fig.subplots_adjust(left=.06, right=.985, top=.8, bottom=.29, wspace=.42)
    fig.savefig(output / "allocation_comparison.png", dpi=170, facecolor=fig.get_facecolor())
    plt.close(fig)


if __name__ == "__main__":
    main()
