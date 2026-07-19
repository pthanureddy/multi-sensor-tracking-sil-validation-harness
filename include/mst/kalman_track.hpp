#pragma once

#include <cstdint>

#include "mst/types.hpp"

namespace mst {

class AxisKalmanFilter {
 public:
  void initialize(double position, double velocity, double position_variance,
                  double velocity_variance) noexcept;
  void predict(double delta_seconds, double acceleration_variance) noexcept;
  void update_position(double measurement, double variance) noexcept;
  void update_velocity(double measurement, double variance) noexcept;

  [[nodiscard]] double position() const noexcept { return position_; }
  [[nodiscard]] double velocity() const noexcept { return velocity_; }
  [[nodiscard]] double position_variance() const noexcept { return covariance_00_; }
  [[nodiscard]] double velocity_variance() const noexcept { return covariance_11_; }

 private:
  double position_{};
  double velocity_{};
  double covariance_00_{1.0};
  double covariance_01_{};
  double covariance_10_{};
  double covariance_11_{1.0};
};

class KalmanTrack {
 public:
  void initialize(std::uint32_t id, const CartesianMeasurement& measurement) noexcept;
  [[nodiscard]] Status predict_to(std::uint64_t timestamp_ms,
                                  double acceleration_variance) noexcept;
  void update(const CartesianMeasurement& measurement) noexcept;
  void mark_missed() noexcept;
  void deactivate() noexcept { active_ = false; }

  [[nodiscard]] bool active() const noexcept { return active_; }
  [[nodiscard]] std::uint32_t id() const noexcept { return id_; }
  [[nodiscard]] std::uint64_t timestamp_ms() const noexcept { return timestamp_ms_; }
  [[nodiscard]] std::uint32_t missed_frames() const noexcept { return missed_frames_; }
  [[nodiscard]] double squared_position_distance(
      const CartesianMeasurement& measurement) const noexcept;
  [[nodiscard]] TrackOutput output() const noexcept;

 private:
  bool active_{false};
  std::uint32_t id_{};
  std::uint64_t timestamp_ms_{};
  std::uint32_t age_frames_{};
  std::uint32_t missed_frames_{};
  AxisKalmanFilter x_axis_{};
  AxisKalmanFilter y_axis_{};
};

}  // namespace mst

