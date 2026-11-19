#!/usr/bin/env python3
"""Summarize offline frontend diagnostics without treating another estimator as ground truth."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read_rows(path):
    with path.open() as stream:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]


def median(rows, column):
    return float(np.median([row[column] for row in rows])) if rows else None


def summarize(directory, method):
    trajectory = read_rows(directory / f"{method}.csv")
    frontend = read_rows(directory / f"{method}.csv.frontend.csv")
    keyframes = {int(row["frame"]) for row in frontend if row["keyframe"]}
    estimates = [row for row in trajectory if int(row["frame"]) in keyframes]
    extractor = "xfeat_klt" if method.startswith("xfeat_klt_") else "xfeat"
    timed = read_rows(directory / extractor / "frontend.csv") if method.startswith("xfeat") else frontend
    return {
        "recording": directory.name,
        "method": method,
        "processed_frames": len(frontend),
        "estimated_frames": len(trajectory),
        "resets": int(max((row["resets"] for row in frontend), default=0)),
        "keyframes": len(keyframes),
        "points_median": median(frontend, "points"),
        "track_age_median": median(frontend, "median_age"),
        "tracked_fraction_median": float(np.median([row["tracked"] / max(row["points"], 1) for row in frontend])) if frontend else None,
        "landmarks_at_keyframes_median": median(estimates, "landmarks"),
        "visual_factors_at_keyframes_median": median(estimates, "vis_factors"),
        "zero_visual_keyframes_fraction": sum(row["vis_factors"] == 0 for row in estimates) / len(estimates) if estimates else None,
        "frontend_ms_median": median(timed, "frontend_ms"),
        "frontend_ms_mean": float(np.mean([row["frontend_ms"] for row in timed])) if timed else None,
        "frontend_ms_p95": float(np.percentile([row["frontend_ms"] for row in timed], 95)) if timed else None,
        "detector_call_fraction": sum(row.get("extract_ms", 0) > 0 for row in timed) / len(timed) if method.startswith("xfeat") and timed else None,
        "backend_ms_median": median(frontend, "backend_ms"),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    methods = ("klt_lio", "xfeat_lio", "xfeat_klt_lio", "klt_visual_imu", "xfeat_visual_imu", "xfeat_klt_visual_imu")
    recordings = sorted(path for path in args.results.iterdir() if path.is_dir() and (path / "klt_lio.csv").exists())
    if not recordings:
        parser.error("no completed recording directories")
    summaries = [summarize(directory, method) for directory in recordings for method in methods if (directory / f"{method}.csv").exists()]
    report = {
        "limitations": [
            "No independent trajectory ground truth; counts and consistency do not establish pose accuracy.",
            "XFeat time comes from Python extraction/matching, not the C++ CSV importer.",
            "Desktop CPU measurements are not ARM deployment benchmarks.",
            "Offline replay does not exercise navigation output or TF keepalive.",
        ],
        "results": summaries,
    }
    (args.results / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    with (args.results / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]))
        writer.writeheader()
        writer.writerows(summaries)
    for result in summaries:
        print(f"{result['recording']} {result['method']}: resets={result['resets']} "
              f"landmarks={result['landmarks_at_keyframes_median']} visual_factors={result['visual_factors_at_keyframes_median']} "
              f"age={result['track_age_median']} frontend_ms={result['frontend_ms_median']:.2f}")

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(len(recordings), 2, figsize=(12, 5 * len(recordings)), squeeze=False)
    for row_index, directory in enumerate(recordings):
        for column, suffix in enumerate(("lio", "visual_imu")):
            axis = axes[row_index, column]
            for frontend, color in (("klt", "tab:blue"), ("xfeat", "tab:orange"), ("xfeat_klt", "tab:green")):
                if not (directory / f"{frontend}_{suffix}.csv").exists():
                    continue
                rows = read_rows(directory / f"{frontend}_{suffix}.csv")
                for segment_index, reset in enumerate(sorted({row["resets"] for row in rows})):
                    segment = [row for row in rows if row["resets"] == reset]
                    axis.plot([row["x"] for row in segment], [row["y"] for row in segment], color=color,
                              label=frontend if segment_index == 0 else None, alpha=0.8)
            axis.set_title(f"{directory.name}: {suffix} (no ground truth; resets split)")
            axis.set_xlabel("x [m]")
            axis.set_ylabel("y [m]")
            axis.axis("equal")
            axis.grid(True)
            axis.legend()
    figure.tight_layout()
    figure.savefig(args.results / "trajectories.png", dpi=160)
    plt.close(figure)


if __name__ == "__main__":
    main()
