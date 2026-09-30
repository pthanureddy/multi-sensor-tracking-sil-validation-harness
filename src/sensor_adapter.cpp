#include "mst/sensor_adapter.hpp"

#include <cmath>

namespace mst {
namespace {

[[nodiscard]] bool finite_positive(const double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

[[nodiscard]] bool valid_polar_position(const double range_m,
                                        const double azimuth_rad,
                                        const double position_variance) noexcept {
  return std::isfinite(range_m) && range_m >= 0.0 &&
         std::isfinite(azimuth_rad) && finite_positive(position_variance);
}

[[nodiscard]] CartesianMeasurement position_only_measurement(
    const std::uint64_t timestamp_ms, const SensorType sensor,
    const double range_m, const double azimuth_rad,
    const double position_variance) noexcept {
  return CartesianMeasurement{
      timestamp_ms,
      sensor,
      range_m * std::cos(azimuth_rad),
      range_m * std::sin(azimuth_rad),
      0.0,
      0.0,
      position_variance,
      1.0,
      false,
  };
}

}  // namespace

ConversionResult to_cartesian(const CameraMeasurement& camera) noexcept {
  ConversionResult result{};
  if (!std::isfinite(camera.x_m) || !std::isfinite(camera.y_m) ||
      !finite_positive(camera.position_variance)) {
    return result;
  }

  result.status = Status::ok;
  result.measurement = CartesianMeasurement{
      camera.timestamp_ms,
      SensorType::camera,
      camera.x_m,
      camera.y_m,
      0.0,
      0.0,
      camera.position_variance,
      1.0,
      false,
  };
  return result;
}

ConversionResult to_cartesian(const RadarMeasurement& radar) noexcept {
  ConversionResult result{};
  if (!valid_polar_position(radar.range_m, radar.azimuth_rad,
                            radar.position_variance) ||
      !std::isfinite(radar.range_rate_mps) ||
      !finite_positive(radar.velocity_variance)) {
    return result;
  }

  const double cosine = std::cos(radar.azimuth_rad);
  const double sine = std::sin(radar.azimuth_rad);
  result.status = Status::ok;
  result.measurement = CartesianMeasurement{
      radar.timestamp_ms,
      SensorType::radar,
      radar.range_m * cosine,
      radar.range_m * sine,
      radar.range_rate_mps * cosine,
      radar.range_rate_mps * sine,
      radar.position_variance,
      radar.velocity_variance,
      true,
  };
  return result;
}

ConversionResult to_cartesian(const LidarMeasurement& lidar) noexcept {
  ConversionResult result{};
  if (!valid_polar_position(lidar.range_m, lidar.azimuth_rad,
                            lidar.position_variance)) {
    return result;
  }
  result.status = Status::ok;
  result.measurement = position_only_measurement(
      lidar.timestamp_ms, SensorType::lidar, lidar.range_m, lidar.azimuth_rad,
      lidar.position_variance);
  return result;
}

ConversionResult to_cartesian(
    const UltrasonicMeasurement& ultrasonic) noexcept {
  ConversionResult result{};
  if (!valid_polar_position(ultrasonic.range_m,
                            ultrasonic.mounting_azimuth_rad,
                            ultrasonic.position_variance)) {
    return result;
  }
  result.status = Status::ok;
  result.measurement = position_only_measurement(
      ultrasonic.timestamp_ms, SensorType::ultrasonic, ultrasonic.range_m,
      ultrasonic.mounting_azimuth_rad, ultrasonic.position_variance);
  return result;
}

}  // namespace mst
