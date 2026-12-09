#include "noise.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <yaml-cpp/yaml.h>

namespace fleetsim::core {
namespace {
constexpr double pi = 0x1.921fb54442d18p+1;
constexpr double tau = 2 * pi;
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr std::array lidar_fields{"range_stddev", "range_stddev_per_meter", "resolution",
  "dropout_probability"};
constexpr std::array odometry_fields{"linear_scale_stddev", "angular_scale_stddev",
  "translation_stddev_per_meter", "translation_stddev_per_radian",
  "rotation_stddev_per_meter", "rotation_stddev_per_radian"};

template <size_t N>
void fields(const Json& input, const std::array<const char*, N>& names, std::string_view path) {
  if (input.is_object() && input.size() == N &&
      std::all_of(names.begin(), names.end(), [&](const char* name) { return input.contains(name); })) {
    return;
  }
  std::string message(path);
  message += " must have exactly these fields: ";
  for (size_t i = 0; i < N; ++i) {
    if (i != 0) message += ", ";
    message += names[i];
  }
  throw std::invalid_argument(message);
}

template <size_t N>
Json channel(const Json& input, const std::array<const char*, N>& names, const char* path) {
  fields(input, names, path);
  Json out = Json::object();
  for (const auto* name : names) {
    const Json& value = input.at(name);
    const double number = value.is_number() ? value.get<double>() : -1;
    if (!std::isfinite(number) || number < 0 ||
        (std::string_view(name) == "dropout_probability" && number >= 1)) {
      throw std::invalid_argument(std::string("Invalid noise value: ") + path + "." + name);
    }
    out[name] = number;
  }
  return out;
}

// Accumulate in decimal so YAML integers outside uint64 are rounded only once.
void accumulate(std::string& digits, unsigned base, unsigned value) {
  for (auto& digit : digits) {
    value += base * unsigned(digit - '0');
    digit = char('0' + value % 10);
    value /= 10;
  }
  while (value != 0) {
    digits += char('0' + value % 10);
    value /= 10;
  }
}

Json yaml_integer(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  const bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  std::string digits("0");
  if (text.find(':') != std::string::npos) {
    size_t start = 0;
    do {
      const auto end = text.find(':', start);
      const auto component = text.substr(start, end - start);
      if (component.empty()) throw std::invalid_argument("Invalid YAML integer");
      if (start == 0) {
        for (const char digit : component) {
          if (digit < '0' || digit > '9') throw std::invalid_argument("Invalid YAML integer");
          accumulate(digits, 10, unsigned(digit - '0'));
        }
      } else {
        size_t consumed = 0;
        const auto number = std::stoul(component, &consumed);
        if (consumed != component.size() || number >= 60) {
          throw std::invalid_argument("Invalid YAML integer");
        }
        accumulate(digits, 60, static_cast<unsigned>(number));
      }
      if (end == std::string::npos) break;
      start = end + 1;
    } while (true);
  } else {
    unsigned base = 10;
    size_t start = 0;
    if (text.size() > 1 && text.front() == '0') {
      base = 8;
      if (text[1] == 'x' || text[1] == 'b') {
        base = text[1] == 'x' ? 16 : 2;
        start = 2;
      }
    }
    if (start == text.size()) throw std::invalid_argument("Invalid YAML integer");
    for (size_t i = start; i < text.size(); ++i) {
      const char c = text[i];
      unsigned digit = c >= '0' && c <= '9' ? unsigned(c - '0') :
        c >= 'a' && c <= 'f' ? unsigned(c - 'a' + 10) :
        c >= 'A' && c <= 'F' ? unsigned(c - 'A' + 10) : 99;
      if (digit >= base) throw std::invalid_argument("Invalid YAML integer");
      accumulate(digits, base, digit);
    }
  }
  if (negative && digits != "0") digits += '-';
  std::reverse(digits.begin(), digits.end());
  return Json::parse(digits);
}

double yaml_float(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  std::string lower = text;
  for (auto& c : lower) {
    if (c >= 'A' && c <= 'Z') c = char(c - 'A' + 'a');
  }
  if (lower == ".inf" || lower == "+.inf") return infinity;
  if (lower == "-.inf") return -infinity;
  if (lower == ".nan") return std::numeric_limits<double>::quiet_NaN();
  static const std::regex decimal(R"(^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$)");
  const auto parse = [&](std::string component) {
    if (!std::regex_match(component, decimal)) throw std::invalid_argument("Invalid YAML float");
    std::istringstream input(component);
    input.imbue(std::locale::classic());
    double out = 0;
    if (!(input >> out)) throw std::invalid_argument("Invalid YAML float");
    return out;
  };
  if (text.find(':') == std::string::npos) return parse(text);
  const bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  double out = 0;
  double factor = 1;
  // The reference expands sexagesimal components from least significant to most significant.
  for (;;) {
    const auto end = text.rfind(':');
    out += factor * parse(text.substr(end == std::string::npos ? 0 : end + 1));
    if (end == std::string::npos) break;
    text.resize(end);
    factor *= 60;
  }
  return negative ? -out : out;
}

Json yaml_value(const YAML::Node& node, unsigned depth = 0) {
  if (depth > 16) throw std::invalid_argument("Invalid nested noise YAML");
  if (node.IsNull()) return nullptr;
  const auto tag = node.Tag();
  if (node.IsMap() && (tag == "?" || tag == "tag:yaml.org,2002:map")) {
    Json values = Json::object();
    for (const auto& row : node) {
      const auto key = yaml_value(row.first, depth + 1);
      if (!key.is_string()) throw std::invalid_argument("YAML mapping keys must be strings");
      const auto& name = key.get_ref<const std::string&>();
      if (values.contains(name)) throw std::invalid_argument("Duplicate YAML key: " + name);
      values[name] = yaml_value(row.second, depth + 1);
    }
    return values;
  }
  if (node.IsSequence() && (tag == "?" || tag == "tag:yaml.org,2002:seq")) {
    Json values = Json::array();
    for (const auto& value : node) values.push_back(yaml_value(value, depth + 1));
    return values;
  }
  if (!node.IsScalar()) throw std::invalid_argument("Unsupported noise YAML value");
  const auto text = node.Scalar();
  if (tag == "!" || tag == "tag:yaml.org,2002:str") return text;
  static const std::regex integer(
    R"(^[+-]?(?:0b[0-1_]+|0[0-7_]+|0|[1-9][0-9_]*|0x[0-9a-fA-F_]+|[1-9][0-9_]*(?::[0-5]?[0-9])+)$)");
  static const std::regex floating(
    R"(^[-+]?(?:[0-9][0-9_]*\.[0-9_]*(?:[eE][-+][0-9]+)?|[0-9][0-9_]*(?::[0-5]?[0-9])+\.[0-9_]*|\.(?:inf|Inf|INF))$|^\.[0-9][0-9_]*(?:[eE][-+][0-9]+)?$|^\.(?:nan|NaN|NAN)$)");
  static const std::regex boolean(R"(^(?:yes|Yes|YES|no|No|NO|true|True|TRUE|false|False|FALSE|on|On|ON|off|Off|OFF)$)");
  static const std::regex timestamp(R"(^[0-9]{4}-[0-9]{1,2}-[0-9]{1,2}(?:$|[Tt \t]))");
  if (tag == "tag:yaml.org,2002:int" || (tag == "?" && std::regex_match(text, integer))) {
    return yaml_integer(text);
  }
  if (tag == "tag:yaml.org,2002:float" || (tag == "?" && std::regex_match(text, floating))) {
    return yaml_float(text);
  }
  if (tag == "tag:yaml.org,2002:bool" || (tag == "?" && std::regex_match(text, boolean))) {
    if (!std::regex_match(text, boolean) && tag != "?") {
      throw std::invalid_argument("Invalid YAML boolean");
    }
    return text[0] == 'y' || text[0] == 'Y' || text[0] == 't' || text[0] == 'T' ||
      ((text[0] == 'o' || text[0] == 'O') && text.size() == 2);
  }
  if (tag == "tag:yaml.org,2002:null") return nullptr;
  if (tag != "?" || std::regex_search(text, timestamp) || text == "<<" || text == "=") {
    throw std::invalid_argument("Unsupported noise YAML scalar");
  }
  return text;
}

uint64_t stream_base(uint64_t seed, std::string_view id, std::string_view channel_name) {
  using noise_detail::fnv1a;
  return seed ^ fnv1a(channel_name, fnv1a("/", fnv1a(id)));
}

double draw(uint64_t base, uint64_t step, uint64_t index) {
  return noise_detail::uniform(noise_detail::stream_word(base, step, index));
}

double normal(uint64_t base, uint64_t step, uint64_t index) {
  const double u1 = draw(base, step, 2 * index);
  const double u2 = draw(base, step, 2 * index + 1);
  return std::sqrt(-2 * std::log1p(-u1)) * std::cos(tau * u2);
}
}  // namespace

Json validate_noise(const Json& input) {
  fields(input, std::array{"version", "lidar", "odometry", "provisional"}, "noise");
  const auto& version = input.at("version");
  if (!version.is_number_integer() || version != 1) {
    throw std::invalid_argument("Unsupported noise version");
  }
  Json out = {{"version", 1}, {"lidar", channel(input.at("lidar"), lidar_fields, "lidar")},
    {"odometry", channel(input.at("odometry"), odometry_fields, "odometry")}};
  const auto& provisional = input.at("provisional");
  if (!provisional.is_array() ||
      !std::all_of(provisional.begin(), provisional.end(), [](const auto& item) { return item.is_string(); })) {
    throw std::invalid_argument("provisional must be a list of field paths");
  }
  std::unordered_set<std::string_view> paths;
  for (const auto& path : provisional) {
    if (!paths.insert(path.get_ref<const std::string&>()).second) {
      throw std::invalid_argument("provisional paths must be unique");
    }
  }
  for (const auto& path : provisional) {
    const auto& text = path.get_ref<const std::string&>();
    const Json* current = &input;
    size_t start = 0;
    for (;;) {
      const auto end = text.find('.', start);
      const auto key = std::string_view(text).substr(start, end - start);
      if (!current->is_object() || !current->contains(key)) {
        throw std::invalid_argument("Unknown provisional field: " + text);
      }
      current = &current->at(key);
      if (end == std::string::npos) break;
      start = end + 1;
    }
  }
  out["provisional"] = provisional;
  return out;
}

Json parse_noise_yaml(std::istream& input) {
  try {
    const auto docs = YAML::LoadAll(input);
    if (input.bad()) throw std::ios_base::failure("Cannot read noise YAML");
    if (docs.size() != 1) throw std::invalid_argument("Expected one noise YAML document");
    return validate_noise(yaml_value(docs.front()));
  } catch (const YAML::Exception& error) {
    throw std::invalid_argument(std::string("Invalid noise YAML: ") + error.what());
  } catch (const std::out_of_range& error) {
    throw std::invalid_argument(error.what());
  }
}

Json load_noise_file(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::ios_base::failure("Cannot read " + path.u8string());
  return parse_noise_yaml(file);
}

namespace noise_detail {
uint64_t fnv1a(std::string_view text, uint64_t hash) {
  for (const unsigned char byte : text) hash = (hash ^ byte) * 0x100000001b3ULL;
  return hash;
}

uint64_t mix64(uint64_t value) {
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}

uint64_t stream_word(uint64_t base, uint64_t step, uint64_t index) {
  return mix64(base + 0x9e3779b97f4a7c15ULL * ((step << 32) + index + 1));
}

double uniform(uint64_t word) {
  return static_cast<double>(word >> 11) * 0x1p-53;
}

double lidar_postprocess(double range, double resolution, double minimum, double maximum) {
  if (resolution != 0) {
    const double multiples = range / resolution;
    if (std::isfinite(multiples)) range = std::rint(multiples) * resolution;
  }
  if (range > maximum) return infinity;
  if (range < minimum) return -infinity;
  return range;
}

double normalize_yaw(double angle) {
  const double reduced = std::remainder(angle, tau);
  return reduced == -pi ? pi : reduced;
}
}  // namespace noise_detail

NoiseModel::NoiseModel(Json canonical, double period) : spec_(std::move(canonical)), period_(period) {
  if (!std::isfinite(period) || period <= 0) {
    throw std::invalid_argument("control_period must be finite and positive");
  }
  for (size_t i = 0; i < lidar_.size(); ++i) lidar_[i] = spec_.at("lidar").at(lidar_fields[i]);
  for (size_t i = 0; i < odometry_.size(); ++i) odometry_[i] = spec_.at("odometry").at(odometry_fields[i]);
}

void NoiseModel::apply(const Observation* previous, Observation& out) {
  using noise_detail::lidar_postprocess;
  using noise_detail::normalize_yaw;
  const auto [range_std, range_slope, resolution, dropout] = lidar_;
  const auto [linear_std, angular_std, trans_m, trans_rad, rot_m, rot_rad] = odometry_;
  if (!previous) biases_.resize(out.robots.size());
  for (size_t i = 0; i < out.robots.size(); ++i) {
    auto& robot = out.robots[i];
    if (!robot.active && !robot.terminated_this_step && previous) continue;
    robot.has_sensed = true;
    robot.sensed_scan = robot.scan;
    if (range_std != 0 || range_slope != 0 || resolution != 0 || dropout != 0) {
      const auto dropout_base = stream_base(out.seed, robot.id, "lidar_dropout");
      const auto range_base = stream_base(out.seed, robot.id, "lidar_range");
      for (size_t beam = 0; beam < robot.sensed_scan.ranges.size(); ++beam) {
        auto& range = robot.sensed_scan.ranges[beam];
        if (!std::isfinite(range)) continue;
        if (dropout != 0 && draw(dropout_base, out.step, beam) < dropout) {
          range = infinity;
          continue;
        }
        const double sigma = range_std + range_slope * range;
        range = lidar_postprocess(range + sigma * normal(range_base, out.step, beam), resolution,
          robot.scan.range_min, robot.scan.range_max);
      }
    }

    auto& bias = biases_[i];
    if (!previous) {
      const auto base = stream_base(out.seed, robot.id, "odometry_bias");
      bias = {linear_std * normal(base, 0, 0), angular_std * normal(base, 0, 1)};
      robot.sensed_pose = robot.pose;
      robot.sensed_velocity = {0, 0};
      continue;
    }
    const auto& last = previous->robots[i];
    const auto& odom = last.sensed_pose;
    const double delta_x = robot.pose[0] - last.pose[0];
    const double delta_y = robot.pose[1] - last.pose[1];
    const double c = std::cos(last.pose[2]), s = std::sin(last.pose[2]);
    const double dx = c * delta_x + s * delta_y, dy = -s * delta_x + c * delta_y;
    const double turn = normalize_yaw(robot.pose[2] - last.pose[2]);
    const double distance = std::hypot(dx, dy);
    const auto base = stream_base(out.seed, robot.id, "odometry");
    double noisy_dx = dx * (1 + bias[0]), noisy_dy = dy * (1 + bias[0]);
    if (distance != 0) {
      const double error = (trans_m * distance + trans_rad * std::abs(turn)) * normal(base, out.step, 0);
      noisy_dx += (dx / distance) * error;
      noisy_dy += (dy / distance) * error;
    }
    const double noisy_turn = turn * (1 + bias[1]) +
      (rot_m * distance + rot_rad * std::abs(turn)) * normal(base, out.step, 1);
    const double oc = std::cos(odom[2]), os = std::sin(odom[2]);
    robot.sensed_pose = {odom[0] + oc * noisy_dx - os * noisy_dy,
      odom[1] + os * noisy_dx + oc * noisy_dy, normalize_yaw(odom[2] + noisy_turn)};
    robot.sensed_velocity = {(noisy_dx < 0 ? -1 : 1) * std::hypot(noisy_dx, noisy_dy) / period_,
      noisy_turn / period_};
  }
}
}  // namespace fleetsim::core
