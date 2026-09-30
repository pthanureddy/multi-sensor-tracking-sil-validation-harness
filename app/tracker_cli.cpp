#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "mst/multi_object_tracker.hpp"
#include "mst/sensor_adapter.hpp"
#include "mst/types.hpp"

namespace {

struct Arguments {
  std::string measurements_path{};
  std::string output_path{};
};

[[nodiscard]] Arguments parse_arguments(const int argc, char* argv[]) {
  Arguments arguments{};
  for (int index = 1; index < argc; ++index) {
    const std::string_view argument{argv[index]};
    if (argument == "--measurements" && index + 1 < argc) {
      arguments.measurements_path = argv[++index];
    } else if (argument == "--output" && index + 1 < argc) {
      arguments.output_path = argv[++index];
    } else {
      throw std::invalid_argument("usage: mst_tracker --measurements INPUT.csv --output OUTPUT.csv");
    }
  }
  if (arguments.measurements_path.empty() || arguments.output_path.empty()) {
    throw std::invalid_argument("usage: mst_tracker --measurements INPUT.csv --output OUTPUT.csv");
  }
  return arguments;
}

[[nodiscard]] std::vector<std::string> split_csv_line(const std::string& line) {
  std::vector<std::string> fields{};
  std::stringstream stream{line};
  std::string field{};
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

[[nodiscard]] mst::ConversionResult parse_measurement(const std::vector<std::string>& fields) {
  if (fields.size() != 7U) {
    return {};
  }
  const auto timestamp = static_cast<std::uint64_t>(std::stoull(fields[0]));
  const double first = std::stod(fields[2]);
  const double second = std::stod(fields[3]);
  const double third = std::stod(fields[4]);
  const double position_variance = std::stod(fields[5]);
  const double velocity_variance = std::stod(fields[6]);
  if (fields[1] == "camera") {
    return mst::to_cartesian(
        mst::CameraMeasurement{timestamp, first, second, position_variance});
  }
  if (fields[1] == "radar") {
    return mst::to_cartesian(mst::RadarMeasurement{timestamp, first, second, third,
                                                    position_variance,
                                                    velocity_variance});
  }
  if (fields[1] == "lidar") {
    return mst::to_cartesian(
        mst::LidarMeasurement{timestamp, first, second, position_variance});
  }
  if (fields[1] == "ultrasonic") {
    return mst::to_cartesian(mst::UltrasonicMeasurement{
        timestamp, first, second, position_variance});
  }
  return {};
}

[[nodiscard]] bool write_frame(
    mst::MultiObjectTracker& tracker,
    const std::uint64_t timestamp_ms,
    const std::array<mst::CartesianMeasurement, mst::kMaxMeasurementsPerFrame>& measurements,
    const std::size_t measurement_count,
    std::ofstream& output) {
  const auto start = std::chrono::steady_clock::now();
  const auto result = tracker.process_frame(
      timestamp_ms, std::span<const mst::CartesianMeasurement>{measurements.data(),
                                                               measurement_count});
  const auto elapsed = std::chrono::steady_clock::now() - start;
  const double processing_us =
      std::chrono::duration<double, std::micro>(elapsed).count();
  if (result.rejected_measurements != 0U) {
    std::cerr << "frame " << timestamp_ms << " rejected "
              << result.rejected_measurements << " measurement(s)\n";
    return false;
  }

  const auto tracks = tracker.outputs();
  for (std::size_t index = 0U; index < tracks.count; ++index) {
    const auto& track = tracks.tracks[index];
    output << track.timestamp_ms << ',' << track.id << ',' << std::fixed
           << std::setprecision(6) << track.x_m << ',' << track.y_m << ','
           << track.vx_mps << ',' << track.vy_mps << ',' << track.age_frames
           << ',' << track.missed_frames << ',' << processing_us << '\n';
  }
  return true;
}

}  // namespace

int main(const int argc, char* argv[]) {
  try {
    const Arguments arguments = parse_arguments(argc, argv);
    std::ifstream input{arguments.measurements_path};
    if (!input) {
      throw std::runtime_error("could not open measurement file");
    }
    std::ofstream output{arguments.output_path};
    if (!output) {
      throw std::runtime_error("could not open output file");
    }
    output << "timestamp_ms,track_id,x_m,y_m,vx_mps,vy_mps,age_frames,missed_frames,processing_us\n";

    mst::MultiObjectTracker tracker{};
    std::array<mst::CartesianMeasurement, mst::kMaxMeasurementsPerFrame> frame{};
    std::size_t frame_count = 0U;
    std::uint64_t frame_timestamp = 0U;
    bool has_frame = false;

    std::string line{};
    std::getline(input, line);
    while (std::getline(input, line)) {
      if (line.empty()) {
        continue;
      }
      const auto conversion = parse_measurement(split_csv_line(line));
      if (conversion.status != mst::Status::ok) {
        throw std::runtime_error("invalid measurement row: " + line);
      }
      const auto& measurement = conversion.measurement;
      if (has_frame && measurement.timestamp_ms != frame_timestamp) {
        if (!write_frame(tracker, frame_timestamp, frame, frame_count, output)) {
          return 2;
        }
        frame_count = 0U;
      }
      if (frame_count >= frame.size()) {
        throw std::runtime_error("measurement frame exceeds fixed capacity");
      }
      frame_timestamp = measurement.timestamp_ms;
      has_frame = true;
      frame[frame_count] = measurement;
      ++frame_count;
    }

    if (has_frame && !write_frame(tracker, frame_timestamp, frame, frame_count, output)) {
      return 2;
    }
    std::cout << "processed measurements from " << arguments.measurements_path
              << " into " << arguments.output_path << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n';
    return 1;
  }
}

