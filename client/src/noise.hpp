#pragma once

#include <fleetsim/core.hpp>
#include <iosfwd>

namespace fleetsim::core {

Json validate_noise(const Json& input);
Json parse_noise_yaml(std::istream& input);
Json load_noise_file(const std::filesystem::path& path);

namespace noise_detail {
uint64_t fnv1a(std::string_view text, uint64_t hash = 0xcbf29ce484222325ULL);
uint64_t mix64(uint64_t value);
uint64_t stream_word(uint64_t base, uint64_t step, uint64_t index);
double uniform(uint64_t word);
double lidar_postprocess(double range, double resolution, double minimum, double maximum);
double normalize_yaw(double angle);
}

class NoiseModel {
public:
  NoiseModel(Json canonical, double period);

  const Json& spec() const { return spec_; }
  void apply(const Observation* previous, Observation& out);

private:
  Json spec_;
  double period_;
  std::array<double, 4> lidar_;
  std::array<double, 6> odometry_;
  std::vector<std::array<double, 2>> biases_;
};

}  // namespace fleetsim::core
