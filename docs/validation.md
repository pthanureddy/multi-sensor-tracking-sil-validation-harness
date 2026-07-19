# Validation record

This file is updated only with measured results from a reproducible run.

The canonical commands are:

```bash
cmake -S . -B build -DMST_WARNINGS_AS_ERRORS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python -m pytest
```

The SIL chain generates 40 frames for two synthetic objects with seed `20260720`, runs the C++ tracker, and evaluates the output. Metrics are written to `build/sil/metrics.json`.

## Verified local run - 20 July 2026

- Compiler: GCC 16.1.0, C++20, strict warnings treated as errors.
- GoogleTest: 15/15 named cases passed.
- CTest: 18/18 targets passed, including generate, track, and evaluate SIL stages.
- pytest: 5/5 tests passed.
- Scenario: 40 frames, two moving objects, 80 truth states, 120 noisy sensor events.
- Matched states: 80/80 (1.000000 state recall).
- Position RMSE: 0.630824 m on this deterministic synthetic scenario.
- Observed host processing time: 3.25 microseconds mean and 4.0 microseconds p95 per frame on this run.

Timing is an observational host measurement, not a deadline or worst-case execution-time result. Accuracy applies only to the checked-in scenario generator and cannot be generalized to road data.
