#pragma once

#include "mst/types.hpp"

namespace mst {

[[nodiscard]] ConversionResult to_cartesian(const CameraMeasurement& camera) noexcept;
[[nodiscard]] ConversionResult to_cartesian(const RadarMeasurement& radar) noexcept;
[[nodiscard]] ConversionResult to_cartesian(const LidarMeasurement& lidar) noexcept;
[[nodiscard]] ConversionResult to_cartesian(
    const UltrasonicMeasurement& ultrasonic) noexcept;

}  // namespace mst
