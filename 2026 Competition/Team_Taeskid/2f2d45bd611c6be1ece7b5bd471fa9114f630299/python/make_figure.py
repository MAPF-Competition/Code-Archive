"""Representative figure: absolute tasks finished, benchmark default vs ours vs SOTA.

Reads data/SOTA_CMP_TABLE.csv (mean over 3 seeds, same search-based planner, 0 collisions).
Shows grouped bars per environment so the comparison is direct and readable. Because
absolute scale differs by ~10x across maps (game ~190 vs random ~1100), we use a small-
multiples layout: one subplot per environment with its own y-axis.
"""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

rows = {r["domain"]: r for r in csv.DictReader(open("data/SOTA_CMP_TABLE.csv"))
        if r["domain"] in ("maze", "room", "random", "city", "game")}
order = ["maze", "room", "random", "city", "game"]
agents = {"maze": 40, "room": 150, "random": 400, "city": 600, "game": 1800}

# methods in display order: benchmark default, our ablation, and SOTA
methods = [
    ("default",   "Benchmark default\n(greedy)",      "#9aa0a6"),
    ("gopt",      "Ours: global matching",            "#7aa9f7"),
    ("gopt_mlp",  "Ours: + learned rebalancing",      "#ea4335"),
    ("gopt_sota", "SOTA scheduler\n(Verstand '24)",    "#34a853"),
]

fig, axes = plt.subplots(1, 5, figsize=(15, 3.7))
for ax, d in zip(axes, order):
    vals = [float(rows[d][k]) for k, _, _ in methods]
    cols = [c for _, _, c in methods]
    bars = ax.bar(range(len(methods)), vals, color=cols, edgecolor="white", width=0.78)
    ax.set_title(f"{d.capitalize()}  ({agents[d]} robots)", fontsize=11, weight="bold")
    ax.set_xticks([]); ax.grid(axis="y", ls=":", alpha=0.5)
    lo = min(vals); hi = max(vals)
    ax.set_ylim(lo * 0.90, hi * 1.10)              # zoom to make differences visible
    for r, v in zip(bars, vals):
        ax.annotate(f"{v:.0f}", (r.get_x()+r.get_width()/2, v),
                    ha="center", va="bottom", fontsize=9, weight="bold")
axes[0].set_ylabel("Tasks finished  (mean of 3 seeds)", fontsize=10)

handles = [plt.Rectangle((0, 0), 1, 1, color=c) for _, _, c in methods]
labels = [l.replace("\n", " ") for _, l, _ in methods]
fig.legend(handles, labels, ncol=4, loc="lower center", frameon=False,
           fontsize=10, bbox_to_anchor=(0.5, -0.06))
fig.suptitle("Task-scheduler comparison under the same fixed search-based (PIBT/LNS) planner — 0 collisions everywhere",
             fontsize=12.5, weight="bold", y=1.04)
fig.tight_layout()
fig.savefig("data/figure_main.png", dpi=200, bbox_inches="tight")
fig.savefig("data/figure_main.pdf", bbox_inches="tight")
print("saved data/figure_main.png / .pdf")
