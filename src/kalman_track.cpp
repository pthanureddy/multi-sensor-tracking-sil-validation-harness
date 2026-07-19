#include "mst/kalman_track.hpp"

#include <algorithm>

namespace mst {
namespace {

constexpr double kMinimumVariance = 1.0e-9;

[[nodiscard]] double bounded_variance(const double value) noexcept {
  return std::max(value, kMinimumVariance);
}

}  // namespace

void AxisKalmanFilter::initialize(const double position, const double velocity,
                                  const double position_variance,
                                  const double velocity_variance) noexcept {
  position_ = position;
  velocity_ = velocity;
  covariance_00_ = bounded_variance(position_variance);
  covariance_01_ = 0.0;
  covariance_10_ = 0.0;
  covariance_11_ = bounded_variance(velocity_variance);
}

void AxisKalmanFilter::predict(const double delta_seconds,
                               const double acceleration_variance) noexcept {
  position_ += velocity_ * delta_seconds;

  const double delta_squared = delta_seconds * delta_seconds;
  const double delta_cubed = delta_squared * delta_seconds;
  const double delta_fourth = delta_squared * delta_squared;
  const double q00 = 0.25 * delta_fourth * acceleration_variance;
  const double q01 = 0.5 * delta_cubed * acceleration_variance;
  const double q11 = delta_squared * acceleration_variance;

  const double prior_00 = covariance_00_;
  const double prior_01 = covariance_01_;
  const double prior_10 = covariance_10_;
  const double prior_11 = covariance_11_;

  covariance_00_ = prior_00 + delta_seconds * (prior_01 + prior_10) +
                   delta_squared * prior_11 + q00;
  covariance_01_ = prior_01 + delta_seconds * prior_11 + q01;
  covariance_10_ = prior_10 + delta_seconds * prior_11 + q01;
  covariance_11_ = prior_11 + q11;
}

void AxisKalmanFilter::update_position(const double measurement,
                                       const double variance) noexcept {
  const double innovation_variance = covariance_00_ + bounded_variance(variance);
  const double gain_position = covariance_00_ / innovation_variance;
  const double gain_velocity = covariance_10_ / innovation_variance;
  const double residual = measurement - position_;
  position_ += gain_position * residual;
  velocity_ += gain_velocity * residual;

  const double prior_00 = covariance_00_;
  const double prior_01 = covariance_01_;
  const double prior_10 = covariance_10_;
  const double prior_11 = covariance_11_;
  covariance_00_ = (1.0 - gain_position) * prior_00;
  covariance_01_ = (1.0 - gain_position) * prior_01;
  covariance_10_ = prior_10 - gain_velocity * prior_00;
  covariance_11_ = prior_11 - gain_velocity * prior_01;
}

void AxisKalmanFilter::update_velocity(const double measurement,
                                       const double variance) noexcept {
  const double innovation_variance = covariance_11_ + bounded_variance(variance);
  const double gain_position = covariance_01_ / innovation_variance;
  const double gain_velocity = covariance_11_ / innovation_variance;
  const double residual = measurement - velocity_;
  position_ += gain_position * residual;
  velocity_ += gain_velocity * residual;

  const double prior_00 = covariance_00_;
  const double prior_01 = covariance_01_;
  const double prior_10 = covariance_10_;
  const double prior_11 = covariance_11_;
  covariance_00_ = prior_00 - gain_position * prior_10;
  covariance_01_ = prior_01 - gain_position * prior_11;
  covariance_10_ = (1.0 - gain_velocity) * prior_10;
  covariance_11_ = (1.0 - gain_velocity) * prior_11;
}

void KalmanTrack::initialize(const std::uint32_t id,
                             const CartesianMeasurement& measurement) noexcept {
  active_ = true;
  id_ = id;
  timestamp_ms_ = measurement.timestamp_ms;
  age_frames_ = 1U;
  missed_frames_ = 0U;
  const double initial_velocity_variance = measurement.has_velocity
                                               ? measurement.velocity_variance
                                               : 25.0;
  x_axis_.initialize(measurement.x_m, measurement.vx_mps,
                     measurement.position_variance, initial_velocity_variance);
  y_axis_.initialize(measurement.y_m, measurement.vy_mps,
                     measurement.position_variance, initial_velocity_variance);
}

Status KalmanTrack::predict_to(const std::uint64_t timestamp_ms,
                               const double acceleration_variance) noexcept {
  if (timestamp_ms < timestamp_ms_) {
    return Status::timestamp_regression;
  }
  if (timestamp_ms == timestamp_ms_) {
    return Status::ok;
  }

  const auto elapsed_ms = timestamp_ms - timestamp_ms_;
  const double delta_seconds = static_cast<double>(elapsed_ms) / 1000.0;
  x_axis_.predict(delta_seconds, acceleration_variance);
  y_axis_.predict(delta_seconds, acceleration_variance);
  timestamp_ms_ = timestamp_ms;
  ++age_frames_;
  return Status::ok;
}

void KalmanTrack::update(const CartesianMeasurement& measurement) noexcept {
  x_axis_.update_position(measurement.x_m, measurement.position_variance);
  y_axis_.update_position(measurement.y_m, measurement.position_variance);
  if (measurement.has_velocity) {
    x_axis_.update_velocity(measurement.vx_mps, measurement.velocity_variance);
    y_axis_.update_velocity(measurement.vy_mps, measurement.velocity_variance);
  }
  missed_frames_ = 0U;
}

void KalmanTrack::mark_missed() noexcept { ++missed_frames_; }

double KalmanTrack::squared_position_distance(
    const CartesianMeasurement& measurement) const noexcept {
  const double delta_x = measurement.x_m - x_axis_.position();
  const double delta_y = measurement.y_m - y_axis_.position();
  return delta_x * delta_x + delta_y * delta_y;
}

TrackOutput KalmanTrack::output() const noexcept {
  return TrackOutput{id_,
                     timestamp_ms_,
                     x_axis_.position(),
                     y_axis_.position(),
                     x_axis_.velocity(),
                     y_axis_.velocity(),
                     age_frames_,
                     missed_frames_};
}

}  // namespace mst

