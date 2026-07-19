# Software requirements and quality goals

## Software requirements

| ID | Requirement | Verification |
|---|---|---|
| SWR-001 | Reject non-finite camera values and non-positive position variance. | GoogleTest |
| SWR-002 | Convert valid radar range, azimuth, and range rate into Cartesian position and radial-velocity components using trigonometric functions. | GoogleTest |
| SWR-003 | Predict each track with a two-axis constant-velocity state transition and configurable acceleration-process variance. | GoogleTest and Python reference test |
| SWR-004 | Apply covariance-weighted position and velocity measurement updates. | GoogleTest and Python reference test |
| SWR-005 | Allow camera and radar evidence at one timestamp to update one associated track. | GoogleTest and SIL replay |
| SWR-006 | Associate a measurement to the nearest predicted track only when it is within the configured Cartesian gate. | GoogleTest |
| SWR-007 | Create unmatched tracks and remove tracks after the configured consecutive-miss limit. | GoogleTest |
| SWR-008 | Reject timestamp regression without mutating the tracker time base. | GoogleTest |
| SWR-009 | Limit the core to 16 tracks and 32 measurements per frame. | GoogleTest |
| SWR-010 | Read ordered camera/radar CSV events and write deterministic track-state CSV output. | CTest SIL chain |
| SWR-011 | Measure position RMSE, state recall, mean processing time, and p95 processing time against independent synthetic truth. | pytest and CTest SIL chain |
| SWR-012 | Generate the same scenario for the same explicit seed. | pytest |

## Quality goals

| ID | Goal | Evidence |
|---|---|---|
| QG-001 Bounded work | The core uses fixed-capacity arrays and caps tracks and frame measurements. | Code review and capacity test |
| QG-002 Determinism | Identical ordered inputs and configuration produce identical track states. | GoogleTest and generator test |
| QG-003 Testability | Sensor conversion, filter math, association, lifecycle, I/O, and evaluation are independently testable. | GoogleTest, pytest, CTest |
| QG-004 Portability | Standard C++20 builds with GCC and Clang. | CI matrix |
| QG-005 Diagnosability | CSV traces preserve timestamped state, age, misses, and processing time. | SIL output |
| QG-006 Code quality | Strict compiler warnings, clang-tidy, cppcheck, ASan, and UBSan run as quality gates. | CI quality job |

