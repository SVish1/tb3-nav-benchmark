"""Summarise all benchmark CSVs: one row per env x config, plus comparison plots.

Usage:  python3 analysis/analyze.py [data/results] [--out analysis/out]
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402

METRICS = ["time_s", "path_length_m", "min_clearance_m", "oscillations", "final_xy_error_m", "true_xy_error_m"]


def load(results_dir: Path) -> pd.DataFrame:
    files = sorted(results_dir.glob("*.csv"))
    if not files:
        raise SystemExit(f"No CSV files in {results_dir}")
    return pd.concat([pd.read_csv(f) for f in files], ignore_index=True)


def summarise(df: pd.DataFrame) -> pd.DataFrame:
    df = df.copy()
    df["success"] = (df["result"] == "succeeded").astype(float)
    ok = df[df["success"] == 1.0]
    rate = df.groupby(["env", "config"])["success"].agg(success_rate="mean", n_goals="count")
    metrics = [m for m in METRICS if m in df.columns]  # older CSVs have no true_xy_error_m
    stats = ok.groupby(["env", "config"])[metrics].agg(["mean", "std"])
    stats.columns = [f"{m}_{s}" for m, s in stats.columns]
    return rate.join(stats).round(3).reset_index()


def plot(summary: pd.DataFrame, out: Path):
    for metric in ["success_rate", "time_s", "oscillations", "min_clearance_m"]:
        col = metric if metric == "success_rate" else f"{metric}_mean"
        err = None if metric == "success_rate" else f"{metric}_std"
        pivot = summary.pivot(index="config", columns="env", values=col)
        errs = None if err is None else summary.pivot(index="config", columns="env", values=err)
        ax = pivot.plot.bar(yerr=errs, capsize=3, figsize=(9, 4.5), rot=30)
        ax.set_title(metric.replace("_", " "))
        ax.set_xlabel("planner + controller + odometry")
        ax.grid(axis="y", alpha=0.3)
        plt.tight_layout()
        plt.savefig(out / f"{metric}.png", dpi=150)
        plt.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results_dir", nargs="?", default="data/results")
    ap.add_argument("--out", default="analysis/out")
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    summary = summarise(load(Path(args.results_dir)))
    summary.to_csv(out / "summary.csv", index=False)
    plot(summary, out)
    print(summary.to_string(index=False))
    print(f"\nSaved summary.csv and plots to {out}/")


if __name__ == "__main__":
    main()
