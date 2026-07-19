# Limitations and evidence boundary

This repository is an educational engineering artifact. It is not Bosch code and is not production ADAS software.

- The inputs are deterministic synthetic software-in-the-loop data, not logged vehicle sensor data.
- No camera image processing, radar point-cloud processing, calibration, synchronization middleware, or environmental model is implemented.
- The radar conversion treats radial velocity as Cartesian components along the line of sight; a production extended Kalman filter would use a nonlinear observation model and calibrated covariance.
- Nearest-neighbor Cartesian gating is intentionally small in scope. It does not solve probabilistic data association, occlusion, track splitting/merging, or difficult crossing targets.
- Host timing is observational and varies by machine. There is no deadline, worst-case execution-time analysis, ECU, RTOS, HIL bench, or real test vehicle.
- The project does not establish functional safety, SOTIF, cybersecurity, AUTOSAR, ASPICE, or homologation compliance.
- MATLAB/Simulink is not used.
- Synthetic accuracy cannot be generalized to road performance.

