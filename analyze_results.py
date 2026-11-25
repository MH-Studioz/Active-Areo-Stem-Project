"""Offline analysis of HIL run CSVs: Cd statistics, t-tests, 300 DPI plots.

Usage
-----
    python3 analyze_results.py --static data/run_static_0_*.csv \
                              --static data/run_static_30_*.csv \
                              --hil data/run_hil_combined_*.csv

Outputs (in plots/)
-------------------
  cd_vs_speed.png             Cd vs speed, static 0 / static 30 / dynamic HIL
  hil_telemetry_timeline.png  speed and active wing angle vs time
  energy_savings.png          cumulative aero energy, static 30 vs HIL
"""

from __future__ import print_function

import argparse
import glob
import os
import sys

import numpy as np
import pandas as pd
from scipy import stats

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MIN_VALID_SPEED_MPS = 0.5

PROBE_COLORS = {
    "static_0": "#1f77b4",
    "static_30": "#d62728",
    "hil": "#2ca02c",
}
PROBE_LABELS = {
    "static_0": "Static 0 deg (low drag)",
    "static_30": "Static 30 deg (high downforce)",
    "hil": "Dynamic HIL",
}


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------
def expand_paths(paths):
    """Expand shell-style globs so quoted patterns work on every platform."""
    resolved = []
    for pattern in paths or []:
        matches = sorted(glob.glob(pattern))
        if not matches and os.path.exists(pattern):
            matches = [pattern]
        resolved.extend(matches)
    return resolved


def load_runs(paths):
    frames = []
    for path in paths:
        frame = pd.read_csv(path)
        frame["source_file"] = os.path.basename(path)
        frames.append(frame)
    if not frames:
        raise SystemExit("No CSV files matched the supplied patterns.")
    data = pd.concat(frames, ignore_index=True)
    numeric_columns = [
        "timestamp_s", "speed_mps", "speed_mph", "accel_mps2",
        "target_angle_deg", "actual_angle_deg", "filtered_grams",
        "drag_force_n", "measured_cd", "baseline_cd_30",
        "drag_reduction_pct", "aero_power_w", "energy_saved_j", "loop_hz",
        "airspeed_mps",
    ]
    for column in numeric_columns:
        if column in data.columns:
            data[column] = pd.to_numeric(data[column], errors="coerce")
    # Cd is computed against measured tunnel airspeed when a run recorded it,
    # otherwise against the simulated trace. All binning uses this column.
    if "airspeed_mps" in data.columns:
        data["analysis_speed_mps"] = data["airspeed_mps"].fillna(
            data["speed_mps"])
    else:
        data["analysis_speed_mps"] = data["speed_mps"]
    return data


def split_groups(data):
    """Split the combined frame by mode into static_0 / static_30 / hil."""
    groups = {}
    if "mode" not in data.columns:
        raise SystemExit("CSV is missing the 'mode' column.")
    for mode in data["mode"].dropna().unique():
        subset = data[data["mode"] == mode]
        if mode == "static_0":
            groups.setdefault("static_0", []).append(subset)
        elif mode == "static_30":
            groups.setdefault("static_30", []).append(subset)
        elif str(mode).startswith("hil"):
            groups.setdefault("hil", []).append(subset)
    return {key: pd.concat(value, ignore_index=True)
            for key, value in groups.items()}


def valid_speed(subset):
    return subset[subset["analysis_speed_mps"] >= MIN_VALID_SPEED_MPS]


# ---------------------------------------------------------------------------
# Statistics
# ---------------------------------------------------------------------------
def summary_table(groups):
    rows = []
    for key in ("static_0", "static_30", "hil"):
        if key not in groups:
            continue
        subset = valid_speed(groups[key])
        if subset.empty:
            continue
        rows.append({
            "condition": PROBE_LABELS[key],
            "samples": len(subset),
            "runs": subset["source_file"].nunique(),
            "mean_speed_mps": subset["analysis_speed_mps"].mean(),
            "mean_cd": subset["measured_cd"].mean(),
            "std_cd": subset["measured_cd"].std(ddof=1),
            "mean_fd_n": subset["drag_force_n"].mean(),
            "std_fd_n": subset["drag_force_n"].std(ddof=1),
            "mean_reduction_pct": subset["drag_reduction_pct"].mean(),
        })
    return pd.DataFrame(rows)


def cell_means(subset, column, bin_width=4.0, max_speed=36.0, min_samples=5):
    """One mean per (run, speed bin) - the independent statistical unit."""
    valid = valid_speed(subset)
    valid = valid[valid["analysis_speed_mps"] <= max_speed]
    valid = valid[["source_file", "analysis_speed_mps", column]].dropna()
    if valid.empty:
        return pd.DataFrame(columns=["source_file", "bin_center", column, "n"])
    edges = np.arange(0.0, max_speed + bin_width, bin_width)
    valid = valid.assign(bin=pd.cut(valid["analysis_speed_mps"], bins=edges))
    cells = (valid.groupby(["source_file", "bin"], observed=False)[column]
             .agg(mean="mean", n="count").reset_index())
    cells = cells[cells["n"] >= min_samples]
    cells["bin_center"] = cells["bin"].apply(
        lambda interval: round(float(interval.mid), 3))
    return cells.rename(columns={"mean": column})[
        ["source_file", "bin_center", column, "n"]]


def run_ttest(groups, bin_width=4.0, min_samples=5, stream=sys.stdout):
    """Two-sample t-test on per-run, per-speed-bin means.

    Aggregating first stops autocorrelated 10 Hz ticks from counting as
    independent observations (pseudo-replication), which would drive every
    p-value to ~0 regardless of the physics. Only speed bins covered by both
    conditions are compared, so speed is not confounded with wing angle.
    """
    results = []
    if "static_30" not in groups or "hil" not in groups:
        stream.write("\n[skip] t-test needs both static_30 and hil runs.\n")
        return results

    stream.write("\nStatistical unit: mean per run per %.0f m/s speed bin "
                 "(>= %d samples per cell), shared bins only.\n"
                 % (bin_width, min_samples))
    runs_static = groups["static_30"]["source_file"].nunique()
    runs_hil = groups["hil"]["source_file"].nunique()
    if runs_static < 3 or runs_hil < 3:
        stream.write("  [note] %d vs %d runs - p-values are preliminary; "
                     "follow the repeat protocol in README.md.\n"
                     % (runs_static, runs_hil))

    for label, column in (("Cd", "measured_cd"), ("Fd", "drag_force_n")):
        baseline = cell_means(groups["static_30"], column, bin_width,
                              min_samples=min_samples)
        active = cell_means(groups["hil"], column, bin_width,
                            min_samples=min_samples)
        shared = sorted(set(baseline["bin_center"]) &
                        set(active["bin_center"]))
        baseline = baseline[baseline["bin_center"].isin(shared)]
        active = active[active["bin_center"].isin(shared)]
        if len(baseline) < 2 or len(active) < 2:
            stream.write("  [skip] %s: not enough shared (run, bin) cells "
                         "(%d vs %d over %d bins). Add repeats, widen bins "
                         "with --bin-width, or match speed ranges.\n"
                         % (label, len(baseline), len(active), len(shared)))
            continue
        t_stat, p_value = stats.ttest_ind(baseline[column], active[column])
        results.append({"metric": label, "t": t_stat, "p": p_value,
                        "cells_static": len(baseline),
                        "cells_hil": len(active), "bins": len(shared)})
        stream.write(
            "  %-3s cells = %d vs %d over %d shared bins   t = %7.3f   "
            "p = %.4f   -> %s\n" % (
                label, len(baseline), len(active), len(shared), t_stat, p_value,
                "significant (p < 0.05)" if p_value < 0.05
                else "not significant (p >= 0.05)"))
    return results


def binned_cd(subset, bin_width=4.0, max_speed=36.0, min_count=3):
    """Mean/std Cd per speed bin; bins with too few samples are dropped."""
    edges = np.arange(0.0, max_speed + bin_width, bin_width)
    valid = valid_speed(subset).copy()
    valid = valid[valid["analysis_speed_mps"] <= max_speed]
    if valid.empty:
        return np.array([]), np.array([]), np.array([])
    valid["bin"] = pd.cut(valid["analysis_speed_mps"], bins=edges)
    grouped = valid.groupby("bin", observed=False)["measured_cd"]
    counts = grouped.count()
    means = grouped.mean()
    stds = grouped.std(ddof=1).fillna(0.0)
    centers = np.array([interval.mid for interval in means.index])
    keep = counts.values >= min_count
    return centers[keep], means.values[keep], stds.values[keep]


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def plot_cd_vs_speed(groups, out_dir):
    fig, axis = plt.subplots(figsize=(9.0, 5.6))
    plotted = False
    for key in ("static_0", "static_30", "hil"):
        if key not in groups:
            continue
        centers, means, stds = binned_cd(groups[key])
        if len(centers) == 0:
            continue
        axis.errorbar(centers, means, yerr=stds, fmt="o-", capsize=4,
                      linewidth=1.8, markersize=5, alpha=0.9,
                      color=PROBE_COLORS[key], label=PROBE_LABELS[key])
        plotted = True
    if not plotted:
        plt.close(fig)
        return None
    axis.set_xlabel("Airspeed (m/s)")
    axis.set_ylabel(r"Drag coefficient  $C_d$  (-)")
    axis.set_title("Drag Coefficient vs Speed - 1:18 Civic Type R "
                   "(12 in x 10 in tunnel, 8.78% blockage)")
    axis.grid(True, alpha=0.3)
    axis.legend(loc="best", framealpha=0.9)
    fig.tight_layout()
    path = os.path.join(out_dir, "cd_vs_speed.png")
    fig.savefig(path, dpi=300)
    plt.close(fig)
    return path


def plot_hil_timeline(groups, out_dir):
    if "hil" not in groups or groups["hil"].empty:
        return None
    # Longest single run gives the most complete timeline.
    runs = groups["hil"].groupby("source_file")
    longest = max(runs, key=lambda item: len(item[1]))[1]
    longest = longest.sort_values("timestamp_s")

    fig, axis = plt.subplots(figsize=(10.0, 5.6))
    axis.plot(longest["timestamp_s"], longest["speed_mps"],
              color="#1f77b4", linewidth=1.8, label="Speed")
    if ("airspeed_mps" in longest.columns and
            longest["airspeed_mps"].notna().any() and
            (longest["airspeed_mps"] - longest["speed_mps"]).abs().max() > 0.5):
        axis.plot(longest["timestamp_s"], longest["airspeed_mps"],
                  color="#17becf", linewidth=1.2, linestyle=":",
                  label="Tunnel airspeed")
    axis.set_xlabel("Time (s)")
    axis.set_ylabel("Speed (m/s)", color="#1f77b4")
    axis.tick_params(axis="y", labelcolor="#1f77b4")
    axis.grid(True, alpha=0.3)

    twin = axis.twinx()
    twin.plot(longest["timestamp_s"], longest["target_angle_deg"],
              color="#ff7f0e", linewidth=1.2, linestyle="--", alpha=0.8,
              label="Target wing angle")
    twin.plot(longest["timestamp_s"], longest["actual_angle_deg"],
              color="#d62728", linewidth=1.8, label="Actual wing angle")
    twin.set_ylabel("Wing angle (deg)", color="#d62728")
    twin.tick_params(axis="y", labelcolor="#d62728")
    twin.set_ylim(-2, 34)

    handles_left, labels_left = axis.get_legend_handles_labels()
    handles_right, labels_right = twin.get_legend_handles_labels()
    axis.legend(handles_left + handles_right, labels_left + labels_right,
                loc="upper left", framealpha=0.9)
    axis.set_title("Dynamic HIL Telemetry - closed-loop wing response (%s)"
                   % longest["mode"].iloc[0])
    fig.tight_layout()
    path = os.path.join(out_dir, "hil_telemetry_timeline.png")
    fig.savefig(path, dpi=300)
    plt.close(fig)
    return path


def cumulative_energy(subset):
    ordered = subset.sort_values("timestamp_s")
    times = ordered["timestamp_s"].values
    power = ordered["aero_power_w"].fillna(0.0).values
    if len(times) < 2:
        return times, np.zeros(len(times))
    dt = np.diff(times, prepend=times[0])
    dt[0] = 0.0
    return times, np.cumsum(power * dt)


def plot_energy_savings(groups, out_dir):
    if "static_30" not in groups or "hil" not in groups:
        return None
    baseline_runs = groups["static_30"].groupby("source_file")
    hil_runs = groups["hil"].groupby("source_file")
    baseline = max(baseline_runs, key=lambda item: len(item[1]))[1]
    active = max(hil_runs, key=lambda item: len(item[1]))[1]

    t_static, e_static = cumulative_energy(baseline)
    t_hil, e_hil = cumulative_energy(active)

    fig, axis = plt.subplots(figsize=(9.6, 5.6))
    axis.plot(t_static, e_static, color="#d62728", linewidth=1.8,
              label="Static 30 deg baseline")
    axis.plot(t_hil, e_hil, color="#2ca02c", linewidth=1.8,
              label="Dynamic HIL")
    if len(e_static) and len(e_hil):
        axis.fill_between(t_hil, e_hil,
                          np.interp(t_hil, t_static, e_static),
                          color="#2ca02c", alpha=0.15,
                          label="Energy saved")
    axis.set_xlabel("Time (s)")
    axis.set_ylabel("Cumulative aerodynamic energy (J)")
    axis.set_title("Aerodynamic Energy: static 30 deg vs dynamic active wing")
    axis.grid(True, alpha=0.3)
    axis.legend(loc="upper left", framealpha=0.9)
    fig.tight_layout()
    path = os.path.join(out_dir, "energy_savings.png")
    fig.savefig(path, dpi=300)
    plt.close(fig)
    return path


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser():
    parser = argparse.ArgumentParser(
        description="Analyse HIL CSVs: Cd, t-tests and 300 DPI poster plots.")
    # action="append" keeps repeated flags (--static a --static b) instead of
    # letting the last occurrence overwrite the earlier ones.
    parser.add_argument("--static", nargs="+", action="append", default=[],
                        metavar="CSV",
                        help="Static baseline CSV(s) (static_0 and/or static_30). "
                             "Repeat the flag or pass several files at once.")
    parser.add_argument("--hil", nargs="+", action="append", default=[],
                        metavar="CSV",
                        help="Dynamic HIL CSV(s) (hil_city / hil_highway / "
                             "hil_combined). Repeat the flag or pass several "
                             "files at once.")
    parser.add_argument("--bin-width", type=float, default=4.0,
                        help="Speed-bin width in m/s for the t-test cells "
                             "(default 4).")
    parser.add_argument("--min-bin-samples", type=int, default=5,
                        help="Minimum ticks for a (run, bin) cell to count "
                             "(default 5).")
    parser.add_argument("--out-dir", default=os.path.join(SCRIPT_DIR, "plots"))
    parser.add_argument("--dpi", type=int, default=300)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    matplotlib.rcParams["savefig.dpi"] = args.dpi
    matplotlib.rcParams["font.size"] = 10

    static_patterns = [item for group in args.static for item in group]
    hil_patterns = [item for group in args.hil for item in group]
    static_paths = expand_paths(static_patterns)
    hil_paths = expand_paths(hil_patterns)
    if not static_paths and not hil_paths:
        build_parser().error("provide at least one --static or --hil CSV")

    data = load_runs(static_paths + hil_paths)
    groups = split_groups(data)

    print("=" * 78)
    print(" HIL ANALYSIS - %d file(s), %d rows" %
          (len(static_paths) + len(hil_paths), len(data)))
    sources = (data["airspeed_source"].dropna().unique()
               if "airspeed_source" in data.columns else [])
    measured = any(str(source) != "sim" for source in sources)
    print(" Speed basis: %s" % ("measured tunnel airspeed" if measured
                                 else "simulated vehicle speed"))
    print("=" * 78)

    table = summary_table(groups)
    if not table.empty:
        print("\nCondition summary (v >= %.1f m/s)" % MIN_VALID_SPEED_MPS)
        printable = table.copy()
        for column in ("mean_speed_mps", "mean_cd", "std_cd", "mean_fd_n",
                       "std_fd_n", "mean_reduction_pct"):
            printable[column] = printable[column].map(lambda v: round(v, 4))
        print(printable.to_string(index=False))
    else:
        print("No usable rows found (all speeds below %.1f m/s)."
              % MIN_VALID_SPEED_MPS)

    run_ttest(groups, bin_width=args.bin_width,
              min_samples=args.min_bin_samples)

    if not os.path.isdir(args.out_dir):
        os.makedirs(args.out_dir)

    written = []
    for plotter in (plot_cd_vs_speed, plot_hil_timeline, plot_energy_savings):
        try:
            path = plotter(groups, args.out_dir)
        except Exception as exc:
            print("[warn] %s failed: %s" % (plotter.__name__, exc))
            path = None
        if path:
            written.append(path)

    print("\nPlots (%d DPI):" % args.dpi)
    if written:
        for path in written:
            print("  %s" % path)
    else:
        print("  none written - check that the CSVs contain the expected modes")

    return 0


if __name__ == "__main__":
    sys.exit(main())
