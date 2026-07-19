#pragma once

#include "mst/types.hpp"

namespace mst {

[[nodiscard]] ConversionResult to_cartesian(const RadarMeasurement& radar) noexcept;
[[nodiscard]] ConversionResult to_cartesian(const CameraMeasurement& camera) noexcept;

}  // namespace mst

