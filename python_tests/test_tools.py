from __future__ import annotations

import csv
from pathlib import Path

import pytest

from tools.evaluate_tracks import evaluate
from tools.generate_sil_scenario import generate
from tools.reference_filter import AxisFilter


def test_reference_prediction_matches_constant_velocity_equation() -> None:
    tracker = AxisFilter.initialized(5.0, 3.0, 1.0, 1.0)
    tracker.predict(2.0, 0.5)
    assert tracker.position == pytest.approx(11.0)
    assert tracker.velocity == pytest.approx(3.0)
    assert tracker.p00 > 1.0


def test_reference_updates_reduce_position_and_velocity_residuals() -> None:
    tracker = AxisFilter.initialized(0.0, 0.0, 4.0, 9.0)
    tracker.update_position(10.0, 0.25)
    assert abs(10.0 - tracker.position) < 10.0
    tracker.update_velocity(6.0, 0.25)
    assert abs(6.0 - tracker.velocity) < 6.0


def test_generator_is_deterministic(tmp_path: Path) -> None:
    first_measurements, first_truth = generate(tmp_path / "first", frames=5, seed=7)
    second_measurements, second_truth = generate(tmp_path / "second", frames=5, seed=7)
    assert first_measurements.read_text(encoding="utf-8") == second_measurements.read_text(encoding="utf-8")
    assert first_truth.read_text(encoding="utf-8") == second_truth.read_text(encoding="utf-8")


def test_generator_writes_expected_scenario_size(tmp_path: Path) -> None:
    measurements_path, truth_path = generate(tmp_path, frames=4)
    with measurements_path.open(newline="", encoding="utf-8") as handle:
        measurement_rows = list(csv.DictReader(handle))
    with truth_path.open(newline="", encoding="utf-8") as handle:
        truth_rows = list(csv.DictReader(handle))
    assert len(truth_rows) == 8
    assert len(measurement_rows) == 22
    assert {row["sensor"] for row in measurement_rows} == {
        "camera",
        "radar",
        "lidar",
        "ultrasonic",
    }


def test_evaluator_reports_perfect_tracks(tmp_path: Path) -> None:
    truth = tmp_path / "truth.csv"
    tracks = tmp_path / "tracks.csv"
    truth.write_text(
        "timestamp_ms,object_id,x_m,y_m,vx_mps,vy_mps\n"
        "0,a,1.0,2.0,3.0,4.0\n"
        "0,b,10.0,20.0,0.0,0.0\n",
        encoding="utf-8",
    )
    tracks.write_text(
        "timestamp_ms,track_id,x_m,y_m,vx_mps,vy_mps,age_frames,missed_frames,processing_us\n"
        "0,1,1.0,2.0,3.0,4.0,1,0,5.0\n"
        "0,2,10.0,20.0,0.0,0.0,1,0,5.0\n",
        encoding="utf-8",
    )
    metrics = evaluate(truth, tracks)
    assert metrics["position_rmse_m"] == 0.0
    assert metrics["state_recall"] == 1.0
    assert metrics["truth_states"] == 2

