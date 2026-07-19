#include "mst/radar_adapter.hpp"

#include <cmath>

namespace mst {
namespace {

[[nodiscard]] bool finite_positive(const double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

ConversionResult to_cartesian(const RadarMeasurement& radar) noexcept {
  ConversionResult result{};
  if (!std::isfinite(radar.range_m) || radar.range_m < 0.0 ||
      !std::isfinite(radar.azimuth_rad) || !std::isfinite(radar.range_rate_mps) ||
      !finite_positive(radar.position_variance) ||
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

}  // namespace mst

