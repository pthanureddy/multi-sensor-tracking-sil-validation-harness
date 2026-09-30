#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace mst {

constexpr std::size_t kMaxTracks = 16U;
constexpr std::size_t kMaxMeasurementsPerFrame = 32U;

enum class SensorType : std::uint8_t {
  camera,
  radar,
  lidar,
  ultrasonic,
};

enum class Status : std::uint8_t {
  ok,
  invalid_measurement,
  timestamp_regression,
  capacity_exceeded,
};

struct CameraMeasurement {
  std::uint64_t timestamp_ms{};
  double x_m{};
  double y_m{};
  double position_variance{};
};

struct RadarMeasurement {
  std::uint64_t timestamp_ms{};
  double range_m{};
  double azimuth_rad{};
  double range_rate_mps{};
  double position_variance{};
  double velocity_variance{};
};

struct LidarMeasurement {
  std::uint64_t timestamp_ms{};
  double range_m{};
  double azimuth_rad{};
  double position_variance{};
};

struct UltrasonicMeasurement {
  std::uint64_t timestamp_ms{};
  double range_m{};
  double mounting_azimuth_rad{};
  double position_variance{};
};

struct CartesianMeasurement {
  std::uint64_t timestamp_ms{};
  SensorType sensor{SensorType::camera};
  double x_m{};
  double y_m{};
  double vx_mps{};
  double vy_mps{};
  double position_variance{1.0};
  double velocity_variance{1.0};
  bool has_velocity{false};
};

struct ConversionResult {
  Status status{Status::invalid_measurement};
  CartesianMeasurement measurement{};
};

struct TrackerConfig {
  double acceleration_variance{2.0};
  double association_gate_m{4.0};
  std::uint32_t maximum_missed_frames{3U};
};

struct TrackOutput {
  std::uint32_t id{};
  std::uint64_t timestamp_ms{};
  double x_m{};
  double y_m{};
  double vx_mps{};
  double vy_mps{};
  std::uint32_t age_frames{};
  std::uint32_t missed_frames{};
};

struct OutputBuffer {
  std::array<TrackOutput, kMaxTracks> tracks{};
  std::size_t count{};
};

struct ProcessResult {
  Status status{Status::ok};
  std::size_t accepted_measurements{};
  std::size_t rejected_measurements{};
};

}  // namespace mst

