#include "mst/multi_object_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mst {
namespace {

[[nodiscard]] bool valid_measurement(const CartesianMeasurement& measurement,
                                     const std::uint64_t timestamp_ms) noexcept {
  const bool common_values = measurement.timestamp_ms == timestamp_ms &&
                             std::isfinite(measurement.x_m) &&
                             std::isfinite(measurement.y_m) &&
                             std::isfinite(measurement.position_variance) &&
                             measurement.position_variance > 0.0;
  const bool velocity_values = !measurement.has_velocity ||
                               (std::isfinite(measurement.vx_mps) &&
                                std::isfinite(measurement.vy_mps) &&
                                std::isfinite(measurement.velocity_variance) &&
                                measurement.velocity_variance > 0.0);
  return common_values && velocity_values;
}

}  // namespace

ProcessResult MultiObjectTracker::process_frame(
    const std::uint64_t timestamp_ms,
    const std::span<const CartesianMeasurement> measurements) noexcept {
  ProcessResult result{};
  if (has_timestamp_ && timestamp_ms < last_timestamp_ms_) {
    result.status = Status::timestamp_regression;
    result.rejected_measurements = measurements.size();
    return result;
  }

  for (auto& track : tracks_) {
    if (track.active() &&
        track.predict_to(timestamp_ms, config_.acceleration_variance) != Status::ok) {
      result.status = Status::timestamp_regression;
      result.rejected_measurements = measurements.size();
      return result;
    }
  }

  std::array<bool, kMaxTracks> updated{};
  const std::size_t process_count =
      measurements.size() < kMaxMeasurementsPerFrame ? measurements.size()
                                                      : kMaxMeasurementsPerFrame;
  for (std::size_t index = 0U; index < process_count; ++index) {
    const auto& measurement = measurements[index];
    if (!valid_measurement(measurement, timestamp_ms)) {
      ++result.rejected_measurements;
      result.status = Status::invalid_measurement;
      continue;
    }

    std::size_t slot = best_association(measurement);
    if (slot == kMaxTracks) {
      slot = first_free_slot();
      if (slot == kMaxTracks) {
        ++result.rejected_measurements;
        result.status = Status::capacity_exceeded;
        continue;
      }
      tracks_[slot].initialize(next_track_id_, measurement);
      ++next_track_id_;
    } else {
      tracks_[slot].update(measurement);
    }
    updated[slot] = true;
    ++result.accepted_measurements;
  }

  if (measurements.size() > process_count) {
    result.rejected_measurements += measurements.size() - process_count;
    result.status = Status::capacity_exceeded;
  }

  for (std::size_t index = 0U; index < tracks_.size(); ++index) {
    auto& track = tracks_[index];
    if (track.active() && !updated[index]) {
      track.mark_missed();
      if (track.missed_frames() > config_.maximum_missed_frames) {
        track.deactivate();
      }
    }
  }

  has_timestamp_ = true;
  last_timestamp_ms_ = timestamp_ms;
  return result;
}

OutputBuffer MultiObjectTracker::outputs() const noexcept {
  OutputBuffer buffer{};
  for (const auto& track : tracks_) {
    if (track.active()) {
      buffer.tracks[buffer.count] = track.output();
      ++buffer.count;
    }
  }
  return buffer;
}

std::size_t MultiObjectTracker::active_track_count() const noexcept {
  return static_cast<std::size_t>(
      std::count_if(tracks_.begin(), tracks_.end(),
                    [](const KalmanTrack& track) { return track.active(); }));
}

std::size_t MultiObjectTracker::best_association(
    const CartesianMeasurement& measurement) const noexcept {
  const double gate_squared = config_.association_gate_m * config_.association_gate_m;
  double best_distance = std::numeric_limits<double>::max();
  std::size_t best_slot = kMaxTracks;
  for (std::size_t index = 0U; index < tracks_.size(); ++index) {
    if (!tracks_[index].active()) {
      continue;
    }
    const double distance = tracks_[index].squared_position_distance(measurement);
    if (distance <= gate_squared && distance < best_distance) {
      best_distance = distance;
      best_slot = index;
    }
  }
  return best_slot;
}

std::size_t MultiObjectTracker::first_free_slot() const noexcept {
  for (std::size_t index = 0U; index < tracks_.size(); ++index) {
    if (!tracks_[index].active()) {
      return index;
    }
  }
  return kMaxTracks;
}

}  // namespace mst
