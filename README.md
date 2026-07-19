# Multi-Sensor Tracking SIL Validation Harness

A C++20 and Python engineering exercise for deterministic software-in-the-loop validation of a small camera/radar object-tracking path.

Python generates noisy sensor events and independent ground truth. The C++ application converts radar polar measurements, predicts and updates fixed-capacity constant-velocity Kalman tracks, applies gated nearest-neighbor association, and records state/timing traces. Python evaluates the C++ output using position RMSE and state recall.

## Evidence boundary

This is not Bosch code, production ADAS software, a vehicle-tested tracker, or a safety argument. It uses synthetic SIL data and a deliberately limited measurement/association model. See [limitations](docs/limitations.md).

## Implemented engineering evidence

- C++20 object-oriented components for sensor conversion, state estimation, track lifecycle, and association.
- Two-axis constant-velocity filter with explicit 2x2 covariance math.
- Trigonometric radar range/azimuth/range-rate conversion.
- Camera position and radar position/velocity fusion.
- Fixed capacity of 16 tracks and 32 measurements per frame.
- Executable Python reference for the filter equations.
- Deterministic two-object SIL scenario generation and independent evaluation.
- GoogleTest, pytest, CTest, GCC/Clang CI, clang-tidy, cppcheck, ASan, and UBSan.
- Twelve traced software requirements and six quality goals.

## Architecture

```text
Python scenario generator -> camera/radar CSV -> C++ tracker -> track CSV
          |                                              |
          +--------------- ground truth -----------------+-> Python evaluator
```

See [architecture](docs/architecture.md), [PlantUML class view](docs/tracker-classes.puml), [requirements](docs/requirements.md), and [traceability](docs/traceability.md).

## Build and verify

Prerequisites: CMake 3.20+, a C++20 compiler, and Python 3.10+.

```powershell
cmake -S . -B build -DMST_WARNINGS_AS_ERRORS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python -m pip install -e ".[dev]"
python -m pytest
```

CTest runs the GoogleTest cases and the three-step SIL chain: generate, track, and evaluate.

## Verification snapshot

The verified local run on 20 July 2026 produced:

- 15/15 named GoogleTest cases, 18/18 CTest targets, and 5/5 pytest tests passing;
- 40 synthetic frames, two objects, 80 truth states, and 120 camera/radar events;
- 80/80 matched states and 0.630824 m position RMSE;
- 3.25 microseconds mean and 4.0 microseconds p95 observed `process_frame` time on the local host.

These metrics describe one deterministic synthetic scenario. They are not road-performance, hard-real-time, or production-safety evidence.

## Run manually

```powershell
python tools/generate_sil_scenario.py --output-dir artifacts/sil
./build/mst_tracker --measurements artifacts/sil/measurements.csv --output artifacts/sil/tracks.csv
python tools/evaluate_tracks.py `
  --ground-truth artifacts/sil/ground_truth.csv `
  --tracks artifacts/sil/tracks.csv `
  --metrics artifacts/sil/metrics.json
```

On a multi-config Windows generator, the executable may be under `build/Debug/`.

## Quality gates

```bash
cmake -S . -B build-tidy -DMST_ENABLE_CLANG_TIDY=ON
cmake --build build-tidy --parallel

cppcheck --enable=warning,style,performance,portability --error-exitcode=1 \
  --std=c++20 --suppress=missingIncludeSystem include src app

cmake -S . -B build-sanitized -DMST_ENABLE_SANITIZERS=ON
cmake --build build-sanitized --parallel
ctest --test-dir build-sanitized --output-on-failure
```

## Repository layout

```text
include/mst/       public C++ interfaces and fixed-capacity records
src/               sensor conversion, filter, and tracker implementation
app/               CSV tracker executable
tests/             GoogleTest unit and integration cases
tools/             Python reference, generator, and evaluator
python_tests/      pytest coverage for Python tooling
docs/              architecture, requirements, traceability, validation, limits
.github/workflows/ compiler, test, analysis, and sanitizer gates
```

## License

MIT
