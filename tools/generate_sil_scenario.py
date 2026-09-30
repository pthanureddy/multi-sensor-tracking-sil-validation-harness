"""Generate deterministic camera/radar/lidar/ultrasonic data and truth."""

from __future__ import annotations

import argparse
import csv
import math
import random
from pathlib import Path


OBJECTS = (
    ("vehicle_a", 8.0, 3.0, 7.5, 0.6),
    ("vehicle_b", 42.0, -7.0, -4.0, 1.2),
)


def generate(output_dir: Path, frames: int = 40, seed: int = 20260720) -> tuple[Path, Path]:
    if frames < 2:
        raise ValueError("frames must be at least 2")
    output_dir.mkdir(parents=True, exist_ok=True)
    measurements_path = output_dir / "measurements.csv"
    truth_path = output_dir / "ground_truth.csv"
    random_source = random.Random(seed)

    with measurements_path.open("w", newline="", encoding="utf-8") as measurements_file, truth_path.open(
        "w", newline="", encoding="utf-8"
    ) as truth_file:
        measurements = csv.writer(measurements_file)
        truth = csv.writer(truth_file)
        measurements.writerow(
            ["timestamp_ms", "sensor", "a", "b", "c", "position_variance", "velocity_variance"]
        )
        truth.writerow(["timestamp_ms", "object_id", "x_m", "y_m", "vx_mps", "vy_mps"])

        for frame in range(frames):
            timestamp_ms = frame * 100
            time_seconds = timestamp_ms / 1000.0
            for object_id, initial_x, initial_y, vx, vy in OBJECTS:
                x = initial_x + vx * time_seconds
                y = initial_y + vy * time_seconds
                truth.writerow([timestamp_ms, object_id, f"{x:.9f}", f"{y:.9f}", vx, vy])

                noisy_range = math.hypot(x, y) + random_source.gauss(0.0, 0.20)
                noisy_azimuth = math.atan2(y, x) + random_source.gauss(0.0, 0.003)
                radial_velocity = (x * vx + y * vy) / max(math.hypot(x, y), 1.0e-9)
                noisy_range_rate = radial_velocity + random_source.gauss(0.0, 0.12)
                measurements.writerow(
                    [
                        timestamp_ms,
                        "radar",
                        f"{noisy_range:.9f}",
                        f"{noisy_azimuth:.9f}",
                        f"{noisy_range_rate:.9f}",
                        0.09,
                        0.04,
                    ]
                )

                noisy_lidar_range = math.hypot(x, y) + random_source.gauss(0.0, 0.10)
                noisy_lidar_azimuth = math.atan2(y, x) + random_source.gauss(0.0, 0.0015)
                measurements.writerow(
                    [
                        timestamp_ms,
                        "lidar",
                        f"{noisy_lidar_range:.9f}",
                        f"{noisy_lidar_azimuth:.9f}",
                        0.0,
                        0.04,
                        1.0,
                    ]
                )

                if frame % 2 == 0:
                    camera_x = x + random_source.gauss(0.0, 0.30)
                    camera_y = y + random_source.gauss(0.0, 0.30)
                    measurements.writerow(
                        [timestamp_ms, "camera", f"{camera_x:.9f}", f"{camera_y:.9f}", 0.0, 0.16, 1.0]
                    )

                if frame % 4 == 0:
                    ultrasonic_range = math.hypot(x, y) + random_source.gauss(0.0, 0.35)
                    mounting_azimuth = math.atan2(y, x)
                    measurements.writerow(
                        [
                            timestamp_ms,
                            "ultrasonic",
                            f"{ultrasonic_range:.9f}",
                            f"{mounting_azimuth:.9f}",
                            0.0,
                            0.36,
                            1.0,
                        ]
                    )
    return measurements_path, truth_path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--frames", type=int, default=40)
    parser.add_argument("--seed", type=int, default=20260720)
    arguments = parser.parse_args()
    measurement_path, truth_path = generate(arguments.output_dir, arguments.frames, arguments.seed)
    print(f"generated {measurement_path} and {truth_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

