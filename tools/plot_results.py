"""Plot NEWTON's measured results (reads the CSVs, never invents data).

Usage:  python tools/plot_results.py
Needs:  matplotlib
Writes: docs/images/oscillator_energy.png, docs/images/benchmark.png
"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
OUT = ROOT / "docs" / "images"
OUT.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "figure.facecolor": "#0d0f13", "axes.facecolor": "#13161c", "axes.edgecolor": "#2a2f3a",
    "axes.labelcolor": "#c9d1d9", "xtick.color": "#7d8590", "ytick.color": "#7d8590",
    "text.color": "#c9d1d9", "grid.color": "#232833", "font.size": 10,
})
BLUE, AMBER = "#4fa3ff", "#e6aa46"


def oscillator():
    series = defaultdict(lambda: ([], []))
    with open(RESULTS / "oscillator_timeseries.csv") as f:
        for row in csv.DictReader(f):
            t, e = series[row["method"]]
            t.append(float(row["t"]))
            e.append(float(row["energy_ratio"]))
    fig, ax = plt.subplots(figsize=(8, 4), dpi=150)
    ax.plot(*series["Explicit Euler"], color=AMBER, label="Explicit Euler")
    ax.plot(*series["Semi-implicit Euler"], color=BLUE, label="Semi-implicit Euler")
    ax.set_yscale("log")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("E(t) / E0  (log scale; exact = 1)")
    ax.set_title("Undamped oscillator, k = 10 N/m, m = 1 kg, dt = 0.05 s (measured)")
    ax.grid(True, which="both", alpha=0.6)
    ax.legend(facecolor="#13161c", edgecolor="#2a2f3a")
    fig.tight_layout()
    fig.savefig(OUT / "oscillator_energy.png")


def benchmark():
    data = defaultdict(lambda: ([], [], []))
    with open(RESULTS / "benchmark_results.csv") as f:
        for row in csv.DictReader(f):
            n, mean, p95 = data[row["broad_phase"]]
            n.append(int(row["bodies"]))
            mean.append(float(row["mean_step_ms"]))
            p95.append(float(row["p95_step_ms"]))
    fig, ax = plt.subplots(figsize=(8, 4), dpi=150)
    for key, label, color in [("brute_force", "Brute force O(n^2)", AMBER), ("spatial_hash", "Spatial hash", BLUE)]:
        n, mean, p95 = data[key]
        ax.plot(n, mean, "o-", color=color, label=f"{label}: mean")
        ax.plot(n, p95, "--", color=color, alpha=0.6, label=f"{label}: p95")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("bodies")
    ax.set_ylabel("physics step time (ms)")
    ax.set_title("World::step() time, single thread (measured, see results/hardware.txt)")
    ax.grid(True, which="both", alpha=0.6)
    ax.legend(facecolor="#13161c", edgecolor="#2a2f3a")
    fig.tight_layout()
    fig.savefig(OUT / "benchmark.png")


if __name__ == "__main__":
    oscillator()
    benchmark()
    print("Wrote", OUT / "oscillator_energy.png", "and", OUT / "benchmark.png")
