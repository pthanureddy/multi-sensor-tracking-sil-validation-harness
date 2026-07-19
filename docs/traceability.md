# Requirement-to-test traceability

| Requirement | Tests / executable evidence |
|---|---|
| SWR-001 | `RadarAdapter.RejectsNonFiniteCameraInput` |
| SWR-002 | `RadarAdapter.ConvertsPolarPositionAndRadialVelocity`, `RadarAdapter.RejectsNegativeRange` |
| SWR-003 | `AxisKalmanFilter.PredictsConstantVelocityState`, `test_reference_prediction_matches_constant_velocity_equation` |
| SWR-004 | `AxisKalmanFilter.PositionMeasurementReducesResidual`, `AxisKalmanFilter.VelocityMeasurementUpdatesVelocity`, Python reference update test |
| SWR-005 | `MultiObjectTracker.AssociatesCameraAndRadarToOneTrack`, `mst_sil_run` |
| SWR-006 | `MultiObjectTracker.CreatesSecondTrackOutsideGate` |
| SWR-007 | `MultiObjectTracker.InitializesAndReportsTrack`, `MultiObjectTracker.RemovesTrackAfterConfiguredMisses` |
| SWR-008 | `KalmanTrack.RejectsTimestampRegression`, `MultiObjectTracker.RejectsFrameTimestampRegression` |
| SWR-009 | `MultiObjectTracker.EnforcesFixedTrackCapacity` |
| SWR-010 | `mst_sil_generate`, `mst_sil_run`, `mst_sil_evaluate` |
| SWR-011 | `test_evaluator_reports_perfect_tracks`, `mst_sil_evaluate` |
| SWR-012 | `test_generator_is_deterministic`, `test_generator_writes_expected_scenario_size` |

