#pragma once

#include <array>
#include <span>

#include "mst/kalman_track.hpp"
#include "mst/types.hpp"

namespace mst {

class MultiObjectTracker {
 public:
  explicit MultiObjectTracker(TrackerConfig config = {}) noexcept : config_(config) {}

  [[nodiscard]] ProcessResult process_frame(
      std::uint64_t timestamp_ms,
      std::span<const CartesianMeasurement> measurements) noexcept;
  [[nodiscard]] OutputBuffer outputs() const noexcept;
  [[nodiscard]] std::size_t active_track_count() const noexcept;

 private:
  [[nodiscard]] std::size_t best_association(
      const CartesianMeasurement& measurement) const noexcept;
  [[nodiscard]] std::size_t first_free_slot() const noexcept;

  TrackerConfig config_{};
  std::array<KalmanTrack, kMaxTracks> tracks_{};
  std::uint32_t next_track_id_{1U};
  bool has_timestamp_{false};
  std::uint64_t last_timestamp_ms_{};
};

}  // namespace mst

