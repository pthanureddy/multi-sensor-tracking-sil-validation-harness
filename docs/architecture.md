# Architecture

## Context

The repository exercises a small software-in-the-loop path for two-dimensional object tracking. Python creates independent truth and noisy sensor events. The C++ executable consumes only sensor events, estimates tracks, and writes traceable state output. Python then evaluates the C++ results against truth.

```text
Python deterministic scenario generator
          | measurements.csv                 ground_truth.csv
          v                                          |
Camera adapter ----\                                  |
                    -> fixed-capacity multi-object tracker -> tracks.csv
Radar polar adapter/        |                          |
                            |                          v
              constant-velocity Kalman filters -> Python evaluator -> metrics.json
```

## Components

The repository also includes a reviewable [PlantUML class view](tracker-classes.puml) covering ownership and data flow between the core, adapters, CLI, and Python SIL tools.

### Sensor adapters

The camera adapter validates Cartesian position. The radar adapter validates range, azimuth, radial velocity, and variances, then applies `cos`/`sin` conversion. Radar velocity components are a radial projection; this is a documented simplification, not a full nonlinear radar observation model.

### AxisKalmanFilter

Each spatial axis uses state `[position, velocity]` and a 2x2 covariance. Prediction applies a constant-velocity transition matrix and white-acceleration process-noise terms. Scalar position and velocity updates apply the Kalman gain equations. The same formulas are implemented in the Python reference to make mathematical review easier.

### KalmanTrack

A track owns independent x/y filters, timestamp, age, and consecutive-miss count. It rejects time regression, predicts before association, and resets misses after accepted evidence.

### MultiObjectTracker

The tracker owns 16 statically allocated track slots. For each ordered frame it predicts active tracks, applies nearest-neighbor Cartesian gating, creates unmatched tracks, and retires stale tracks. The algorithm is bounded by 16 tracks and 32 measurements per frame. It is real-time-oriented in structure, but no hard deadline or WCET claim is made.

### CLI and evaluator

The CLI performs allocation-capable file parsing outside the core tracking path, measures each `process_frame` call, and writes track-state records. The evaluator performs timestamp-wise one-to-one nearest matching against truth and reports RMSE, recall, and observed host timing.

## Design choices

- A small explicit 2x2 filter was chosen over a third-party linear-algebra dependency so the equations are inspectable.
- Fixed capacities make core workload limits visible and testable.
- Ground truth is never passed to the C++ tracker.
- Sensor events must be ordered by timestamp; buffering and out-of-order reconciliation are outside scope.
