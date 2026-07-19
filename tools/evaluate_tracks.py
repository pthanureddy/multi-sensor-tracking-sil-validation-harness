"""Evaluate tracker CSV output against independent synthetic ground truth."""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean


def _read_grouped(path: Path) -> dict[int, list[dict[str, str]]]:
    grouped: dict[int, list[dict[str, str]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            grouped[int(row["timestamp_ms"])].append(row)
    return dict(grouped)


def evaluate(ground_truth_path: Path, tracks_path: Path, association_gate_m: float = 4.0) -> dict[str, float | int]:
    truth_by_time = _read_grouped(ground_truth_path)
    tracks_by_time = _read_grouped(tracks_path)
    squared_errors: list[float] = []
    processing_times: list[float] = []
    matched = 0
    expected = 0

    for timestamp, truth_rows in truth_by_time.items():
        track_rows = tracks_by_time.get(timestamp, [])
        expected += len(truth_rows)
        remaining = set(range(len(track_rows)))
        for truth in truth_rows:
            truth_x = float(truth["x_m"])
            truth_y = float(truth["y_m"])
            candidates = []
            for index in remaining:
                track = track_rows[index]
                dx = float(track["x_m"]) - truth_x
                dy = float(track["y_m"]) - truth_y
                candidates.append((dx * dx + dy * dy, index))
            if not candidates:
                continue
            squared_error, best_index = min(candidates)
            if squared_error <= association_gate_m * association_gate_m:
                remaining.remove(best_index)
                squared_errors.append(squared_error)
                processing_times.append(float(track_rows[best_index]["processing_us"]))
                matched += 1

    rmse = math.sqrt(mean(squared_errors)) if squared_errors else math.inf
    recall = matched / expected if expected else 0.0
    sorted_times = sorted(processing_times)
    p95_index = max(0, math.ceil(0.95 * len(sorted_times)) - 1) if sorted_times else 0
    return {
        "frames": len(truth_by_time),
        "truth_states": expected,
        "matched_states": matched,
        "position_rmse_m": round(rmse, 6),
        "state_recall": round(recall, 6),
        "mean_processing_us": round(mean(processing_times), 6) if processing_times else 0.0,
        "p95_processing_us": round(sorted_times[p95_index], 6) if sorted_times else 0.0,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--ground-truth", type=Path, required=True)
    parser.add_argument("--tracks", type=Path, required=True)
    parser.add_argument("--metrics", type=Path, required=True)
    parser.add_argument("--max-rmse", type=float, default=1.0)
    parser.add_argument("--min-recall", type=float, default=0.95)
    arguments = parser.parse_args()
    metrics = evaluate(arguments.ground_truth, arguments.tracks)
    arguments.metrics.parent.mkdir(parents=True, exist_ok=True)
    arguments.metrics.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(metrics, indent=2))
    if float(metrics["position_rmse_m"]) > arguments.max_rmse:
        return 2
    if float(metrics["state_recall"]) < arguments.min_recall:
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

