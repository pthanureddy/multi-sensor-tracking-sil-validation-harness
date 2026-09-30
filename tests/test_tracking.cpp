#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>

#include <gtest/gtest.h>

#include "mst/kalman_track.hpp"
#include "mst/multi_object_tracker.hpp"
#include "mst/sensor_adapter.hpp"
#include "mst/types.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] mst::CartesianMeasurement camera(const std::uint64_t timestamp,
                                               const double x,
                                               const double y) {
  return mst::to_cartesian(mst::CameraMeasurement{timestamp, x, y, 0.25}).measurement;
}

[[nodiscard]] mst::CartesianMeasurement radar(const std::uint64_t timestamp,
                                              const double range,
                                              const double angle,
                                              const double range_rate) {
  return mst::to_cartesian(
             mst::RadarMeasurement{timestamp, range, angle, range_rate, 0.16, 0.09})
      .measurement;
}

[[nodiscard]] mst::CartesianMeasurement lidar(const std::uint64_t timestamp,
                                              const double range,
                                              const double angle) {
  return mst::to_cartesian(
             mst::LidarMeasurement{timestamp, range, angle, 0.09})
      .measurement;
}

[[nodiscard]] mst::CartesianMeasurement ultrasonic(
    const std::uint64_t timestamp, const double range, const double angle) {
  return mst::to_cartesian(
             mst::UltrasonicMeasurement{timestamp, range, angle, 0.36})
      .measurement;
}

TEST(SensorAdapter, ConvertsRadarPositionAndRadialVelocity) {
  const auto result = mst::to_cartesian(
      mst::RadarMeasurement{100U, 10.0, kPi / 2.0, 4.0, 0.25, 0.16});
  ASSERT_EQ(result.status, mst::Status::ok);
  EXPECT_NEAR(result.measurement.x_m, 0.0, 1.0e-9);
  EXPECT_NEAR(result.measurement.y_m, 10.0, 1.0e-9);
  EXPECT_NEAR(result.measurement.vx_mps, 0.0, 1.0e-9);
  EXPECT_NEAR(result.measurement.vy_mps, 4.0, 1.0e-9);
}

TEST(SensorAdapter, RejectsNegativeRadarRange) {
  const auto result = mst::to_cartesian(
      mst::RadarMeasurement{0U, -1.0, 0.0, 0.0, 1.0, 1.0});
  EXPECT_EQ(result.status, mst::Status::invalid_measurement);
}

TEST(SensorAdapter, ConvertsLidarPolarPosition) {
  const auto result = mst::to_cartesian(
      mst::LidarMeasurement{100U, 12.0, kPi / 2.0, 0.09});
  ASSERT_EQ(result.status, mst::Status::ok);
  EXPECT_EQ(result.measurement.sensor, mst::SensorType::lidar);
  EXPECT_NEAR(result.measurement.x_m, 0.0, 1.0e-9);
  EXPECT_NEAR(result.measurement.y_m, 12.0, 1.0e-9);
  EXPECT_FALSE(result.measurement.has_velocity);
}

TEST(SensorAdapter, ConvertsUltrasonicRangeAlongMountingAngle) {
  const auto result = mst::to_cartesian(
      mst::UltrasonicMeasurement{200U, 3.0, kPi, 0.36});
  ASSERT_EQ(result.status, mst::Status::ok);
  EXPECT_EQ(result.measurement.sensor, mst::SensorType::ultrasonic);
  EXPECT_NEAR(result.measurement.x_m, -3.0, 1.0e-9);
  EXPECT_NEAR(result.measurement.y_m, 0.0, 1.0e-9);
  EXPECT_FALSE(result.measurement.has_velocity);
}

TEST(SensorAdapter, RejectsNonFiniteCameraInput) {
  const auto result = mst::to_cartesian(mst::CameraMeasurement{
      0U, std::numeric_limits<double>::quiet_NaN(), 2.0, 1.0});
  EXPECT_EQ(result.status, mst::Status::invalid_measurement);
}

TEST(AxisKalmanFilter, PredictsConstantVelocityState) {
  mst::AxisKalmanFilter filter{};
  filter.initialize(5.0, 3.0, 1.0, 1.0);
  filter.predict(2.0, 0.5);
  EXPECT_NEAR(filter.position(), 11.0, 1.0e-12);
  EXPECT_NEAR(filter.velocity(), 3.0, 1.0e-12);
  EXPECT_GT(filter.position_variance(), 1.0);
}

TEST(AxisKalmanFilter, PositionMeasurementReducesResidual) {
  mst::AxisKalmanFilter filter{};
  filter.initialize(0.0, 0.0, 4.0, 4.0);
  const double before = std::abs(10.0 - filter.position());
  filter.update_position(10.0, 0.25);
  EXPECT_LT(std::abs(10.0 - filter.position()), before);
  EXPECT_LT(filter.position_variance(), 4.0);
}

TEST(AxisKalmanFilter, VelocityMeasurementUpdatesVelocity) {
  mst::AxisKalmanFilter filter{};
  filter.initialize(0.0, 0.0, 1.0, 9.0);
  filter.update_velocity(6.0, 0.25);
  EXPECT_GT(filter.velocity(), 5.0);
  EXPECT_LT(filter.velocity_variance(), 9.0);
}

TEST(KalmanTrack, RejectsTimestampRegression) {
  mst::KalmanTrack track{};
  track.initialize(1U, camera(100U, 1.0, 2.0));
  EXPECT_EQ(track.predict_to(99U, 1.0), mst::Status::timestamp_regression);
}

TEST(KalmanTrack, RadarUpdateAddsVelocityEvidence) {
  mst::KalmanTrack track{};
  track.initialize(1U, camera(0U, 10.0, 0.0));
  ASSERT_EQ(track.predict_to(100U, 1.0), mst::Status::ok);
  track.update(radar(100U, 11.0, 0.0, 5.0));
  EXPECT_GT(track.output().vx_mps, 4.0);
}

TEST(MultiObjectTracker, InitializesAndReportsTrack) {
  mst::MultiObjectTracker tracker{};
  const std::array measurements{radar(0U, 10.0, 0.0, 2.0)};
  const auto result = tracker.process_frame(0U, measurements);
  EXPECT_EQ(result.status, mst::Status::ok);
  EXPECT_EQ(result.accepted_measurements, 1U);
  EXPECT_EQ(tracker.active_track_count(), 1U);
  EXPECT_EQ(tracker.outputs().tracks[0].id, 1U);
}

TEST(MultiObjectTracker, AssociatesCameraAndRadarToOneTrack) {
  mst::MultiObjectTracker tracker{};
  const std::array measurements{radar(0U, 10.0, 0.0, 2.0), camera(0U, 10.2, 0.1)};
  const auto result = tracker.process_frame(0U, measurements);
  EXPECT_EQ(result.accepted_measurements, 2U);
  EXPECT_EQ(tracker.active_track_count(), 1U);
}

TEST(MultiObjectTracker, AssociatesFourSensorTypesToOneTrack) {
  mst::MultiObjectTracker tracker{};
  const std::array measurements{
      radar(0U, 10.0, 0.0, 2.0), camera(0U, 10.2, 0.1),
      lidar(0U, 10.1, 0.01), ultrasonic(0U, 9.9, 0.0)};
  const auto result = tracker.process_frame(0U, measurements);
  EXPECT_EQ(result.accepted_measurements, 4U);
  EXPECT_EQ(tracker.active_track_count(), 1U);
}

TEST(MultiObjectTracker, CreatesSecondTrackOutsideGate) {
  mst::MultiObjectTracker tracker{};
  const std::array measurements{camera(0U, 0.0, 0.0), camera(0U, 20.0, 0.0)};
  static_cast<void>(tracker.process_frame(0U, measurements));
  EXPECT_EQ(tracker.active_track_count(), 2U);
}

TEST(MultiObjectTracker, RemovesTrackAfterConfiguredMisses) {
  mst::MultiObjectTracker tracker{mst::TrackerConfig{1.0, 4.0, 1U}};
  const std::array first{camera(0U, 0.0, 0.0)};
  static_cast<void>(tracker.process_frame(0U, first));
  const std::span<const mst::CartesianMeasurement> none{};
  static_cast<void>(tracker.process_frame(100U, none));
  EXPECT_EQ(tracker.active_track_count(), 1U);
  static_cast<void>(tracker.process_frame(200U, none));
  EXPECT_EQ(tracker.active_track_count(), 0U);
}

TEST(MultiObjectTracker, RejectsFrameTimestampRegression) {
  mst::MultiObjectTracker tracker{};
  const std::array first{camera(100U, 0.0, 0.0)};
  static_cast<void>(tracker.process_frame(100U, first));
  const std::array second{camera(99U, 0.0, 0.0)};
  const auto result = tracker.process_frame(99U, second);
  EXPECT_EQ(result.status, mst::Status::timestamp_regression);
  EXPECT_EQ(result.rejected_measurements, 1U);
}

TEST(MultiObjectTracker, EnforcesFixedTrackCapacity) {
  mst::MultiObjectTracker tracker{mst::TrackerConfig{1.0, 0.1, 3U}};
  std::array<mst::CartesianMeasurement, mst::kMaxTracks + 1U> measurements{};
  for (std::size_t index = 0U; index < measurements.size(); ++index) {
    measurements[index] = camera(0U, static_cast<double>(index), 0.0);
  }
  const auto result = tracker.process_frame(0U, measurements);
  EXPECT_EQ(result.status, mst::Status::capacity_exceeded);
  EXPECT_EQ(result.rejected_measurements, 1U);
  EXPECT_EQ(tracker.active_track_count(), mst::kMaxTracks);
}

TEST(MultiObjectTracker, ProducesDeterministicReplay) {
  mst::MultiObjectTracker first{};
  mst::MultiObjectTracker second{};
  const std::array frame0{radar(0U, 10.0, 0.1, 3.0), camera(0U, 9.9, 1.0)};
  const std::array frame1{radar(100U, 10.3, 0.1, 3.0), camera(100U, 10.2, 1.1)};
  static_cast<void>(first.process_frame(0U, frame0));
  static_cast<void>(first.process_frame(100U, frame1));
  static_cast<void>(second.process_frame(0U, frame0));
  static_cast<void>(second.process_frame(100U, frame1));
  const auto first_output = first.outputs();
  const auto second_output = second.outputs();
  ASSERT_EQ(first_output.count, second_output.count);
  ASSERT_EQ(first_output.count, 1U);
  EXPECT_DOUBLE_EQ(first_output.tracks[0].x_m, second_output.tracks[0].x_m);
  EXPECT_DOUBLE_EQ(first_output.tracks[0].vx_mps, second_output.tracks[0].vx_mps);
}

}  // namespace

