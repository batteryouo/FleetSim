#pragma once

#include <fleetsim.h>

#include <array>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fleetsim {

class Error : public std::runtime_error {
public:
  Error(fsim_status code, const char* message) : std::runtime_error(message), code_(code) {}
  fsim_status code() const noexcept { return code_; }
  const char* name() const noexcept { return fsim_status_name(code_); }

private:
  fsim_status code_;
};

namespace detail {
inline void check(fsim_status status) {
  if (status != FSIM_OK) throw Error(status, fsim_last_error());
}
}  // namespace detail

template <typename T>
class Span {
public:
  constexpr Span() noexcept = default;
  constexpr Span(const T* data, size_t size) noexcept : data_(data), size_(size) {}
  constexpr const T* data() const noexcept { return data_; }
  constexpr size_t size() const noexcept { return size_; }
  constexpr const T* begin() const noexcept { return data_; }
  constexpr const T* end() const noexcept { return size_ ? data_ + size_ : data_; }
  constexpr const T& operator[](size_t index) const noexcept { return data_[index]; }

private:
  const T* data_ = nullptr;
  size_t size_ = 0;
};

using Action = std::array<double, 2>;
using Pose = std::array<double, 3>;

class Config {
public:
  explicit Config(std::string text) : text_(std::move(text)) {}

  static Config from_files(const std::filesystem::path& map, const std::filesystem::path& spec,
                           const std::filesystem::path& noise, const std::vector<std::string>& ids) {
    const auto map_path = map.u8string(), spec_path = spec.u8string(), noise_path = noise.u8string();
    std::vector<const char*> names;
    names.reserve(ids.size());
    for (const auto& id : ids) names.push_back(id.c_str());
    const char* empty = nullptr;
    char* text = nullptr;
    detail::check(fsim_config_from_files(map_path.c_str(), spec_path.c_str(),
      noise.empty() ? nullptr : noise_path.c_str(), names.empty() ? &empty : names.data(),
      names.size(), &text));
    const std::unique_ptr<char, decltype(&fsim_string_free)> guard(text, fsim_string_free);
    return Config(text);
  }

  Config& merge(std::string_view patch) {
    const std::string edit(patch);
    char* text = nullptr;
    detail::check(fsim_config_merge(text_.c_str(), edit.c_str(), &text));
    const std::unique_ptr<char, decltype(&fsim_string_free)> guard(text, fsim_string_free);
    text_ = text;
    return *this;
  }

  const std::string& text() const noexcept { return text_; }

private:
  std::string text_;
};

// All views borrow from the current contents of an Observation.
class Scan {
public:
  double angle_min() const noexcept { return value_.angle_min; }
  double angle_max() const noexcept { return value_.angle_max; }
  double angle_increment() const noexcept { return value_.angle_increment; }
  double range_min() const noexcept { return value_.range_min; }
  double range_max() const noexcept { return value_.range_max; }
  Span<const double> ranges() const noexcept { return {value_.ranges, value_.count}; }

private:
  friend class Robot;
  explicit Scan(fsim_scan value) : value_(value) {}
  fsim_scan value_;
};

class Robot {
public:
  std::string_view id() const noexcept { return value_.id; }
  bool active() const noexcept { return value_.active; }
  bool terminated_this_step() const noexcept { return value_.terminated_this_step; }
  Pose pose() const noexcept { return {value_.pose[0], value_.pose[1], value_.pose[2]}; }
  Action velocity() const noexcept { return {value_.velocity[0], value_.velocity[1]}; }
  Scan scan() const noexcept { return Scan(value_.scan); }
  bool has_sensed() const noexcept { return value_.has_sensed; }
  Scan sensed_scan() const noexcept { return Scan(value_.sensed_scan); }
  Pose sensed_pose() const noexcept {
    return {value_.sensed_pose[0], value_.sensed_pose[1], value_.sensed_pose[2]};
  }
  Action sensed_velocity() const noexcept { return {value_.sensed_velocity[0], value_.sensed_velocity[1]}; }

private:
  friend class Observation;
  explicit Robot(fsim_robot_view value) : value_(value) {}
  fsim_robot_view value_;
};

class Event {
public:
  std::string_view type() const noexcept { return value_.type; }
  std::string_view robot() const noexcept { return value_.robot; }
  std::string_view with() const noexcept { return value_.with; }
  std::string_view other() const noexcept { return value_.other; }
  double time() const noexcept { return value_.time; }
  std::string_view json() const noexcept { return value_.json; }

private:
  friend class Observation;
  explicit Event(fsim_event_view value) : value_(value) {}
  fsim_event_view value_;
};

class Door {
public:
  std::string_view id() const noexcept { return value_.id; }
  int32_t state() const noexcept { return value_.state; }
  double fraction() const noexcept { return value_.fraction; }
  bool blocked() const noexcept { return value_.blocked; }

private:
  friend class Observation;
  explicit Door(fsim_door_view value) : value_(value) {}
  fsim_door_view value_;
};

class Obstacle {
public:
  std::string_view id() const noexcept { return value_.id; }
  std::string_view type() const noexcept { return value_.type; }
  Pose pose() const noexcept { return {value_.pose[0], value_.pose[1], value_.pose[2]}; }

private:
  friend class Observation;
  explicit Obstacle(fsim_obstacle_view value) : value_(value) {}
  fsim_obstacle_view value_;
};

class Pedestrians {
public:
  size_t size() const noexcept { return size_; }
  Span<const double> poses() const noexcept { return {poses_, size_ * 3}; }
  Span<const double> velocities() const noexcept { return {velocities_, size_ * 2}; }
  Span<const double> legs() const noexcept { return {legs_, size_ * 4}; }
  std::string_view id(size_t index) const {
    const char* result = fsim_observation_pedestrian_id(observation_, index);
    if (!result) detail::check(observation_ ? FSIM_INVALID_ARGUMENT : FSIM_NULL_ARGUMENT);
    return result;
  }

private:
  friend class Observation;
  explicit Pedestrians(const fsim_observation* value) : observation_(value) {
    size_ = fsim_observation_pedestrians(value, &poses_, &velocities_, &legs_);
  }
  const fsim_observation* observation_;
  const double* poses_ = nullptr;
  const double* velocities_ = nullptr;
  const double* legs_ = nullptr;
  size_t size_ = 0;
};

class Observation {
public:
  Observation() = default;
  uint64_t seed() const noexcept { return fsim_observation_seed(value_.get()); }
  uint64_t step() const noexcept { return fsim_observation_step(value_.get()); }
  double time() const noexcept { return fsim_observation_time(value_.get()); }
  size_t robot_count() const noexcept { return fsim_observation_robot_count(value_.get()); }
  size_t event_count() const noexcept { return fsim_observation_event_count(value_.get()); }
  size_t door_count() const noexcept { return fsim_observation_door_count(value_.get()); }
  size_t obstacle_count() const noexcept { return fsim_observation_obstacle_count(value_.get()); }
  Pedestrians pedestrians() const noexcept { return Pedestrians(value_.get()); }

  Robot robot(size_t index) const {
    fsim_robot_view view{};
    view.struct_size = sizeof(view);
    detail::check(fsim_observation_robot(value_.get(), index, &view));
    return Robot(view);
  }
  Event event(size_t index) const {
    fsim_event_view view{};
    view.struct_size = sizeof(view);
    detail::check(fsim_observation_event(value_.get(), index, &view));
    return Event(view);
  }
  Door door(size_t index) const {
    fsim_door_view view{};
    view.struct_size = sizeof(view);
    detail::check(fsim_observation_door(value_.get(), index, &view));
    return Door(view);
  }
  Obstacle obstacle(size_t index) const {
    fsim_obstacle_view view{};
    view.struct_size = sizeof(view);
    detail::check(fsim_observation_obstacle(value_.get(), index, &view));
    return Obstacle(view);
  }

private:
  friend class World;
  std::unique_ptr<fsim_observation, decltype(&fsim_observation_free)> value_{nullptr, fsim_observation_free};
};

class Recorder {
public:
  static Recorder open(const std::filesystem::path& directory, const fsim_recorder_options* options = nullptr) {
    fsim_recorder* handle = nullptr;
    detail::check(fsim_recorder_open(directory.u8string().c_str(), options, &handle));
    return Recorder(handle);
  }
  void mark(const std::string& label, const char* robot = nullptr, const char* data_json = nullptr) {
    detail::check(fsim_recorder_mark(value_.get(), label.c_str(), robot, data_json));
  }
  void status() const { detail::check(fsim_recorder_status(value_.get(), nullptr)); }
  void close() { detail::check(fsim_recorder_close(value_.get())); }

private:
  friend class World;
  explicit Recorder(fsim_recorder* handle) : value_(handle, fsim_recorder_free) {}
  std::unique_ptr<fsim_recorder, decltype(&fsim_recorder_free)> value_;
};

class World {
public:
  static World launch(const fsim_launch_options* options = nullptr) {
    fsim_world* handle = nullptr;
    detail::check(fsim_world_launch(options, &handle));
    return World(handle);
  }

  static World connect(const std::string& endpoint, uint32_t request_timeout_ms = 0) {
    fsim_world* handle = nullptr;
    detail::check(fsim_world_connect(endpoint.c_str(), request_timeout_ms, &handle));
    return World(handle);
  }

  void configure(const Config& config) {
    detail::check(fsim_world_configure(value_.get(), config.text().data(), config.text().size()));
  }

  Observation reset(uint64_t seed, const std::vector<Pose>& poses, const fsim_reset_options* options = nullptr) {
    Observation obs;
    reset(seed, poses, obs, options);
    return obs;
  }

  void reset(uint64_t seed, const std::vector<Pose>& poses, Observation& obs,
             const fsim_reset_options* options = nullptr) {
    auto* output = obs.value_.get();
    detail::check(fsim_world_reset(value_.get(), seed, flatten(poses), poses.size(), options, &output));
    if (!obs.value_) obs.value_.reset(output);
  }

  void step(const std::vector<Action>& actions, Observation& obs,
            const std::vector<fsim_command>& commands = {}) {
    auto* output = obs.value_.get();
    detail::check(fsim_world_step(value_.get(), flatten(actions), actions.size(),
      commands.data(), commands.size(), &output));
    if (!obs.value_) obs.value_.reset(output);
  }

  void attach_recorder(const Recorder& recorder) {
    detail::check(fsim_world_attach_recorder(value_.get(), recorder.value_.get()));
  }
  void close() { detail::check(fsim_world_close(value_.get())); }

private:
  explicit World(fsim_world* handle) : value_(handle, fsim_world_free) {}

  template <size_t N>
  const double* flatten(const std::vector<std::array<double, N>>& values) {
    buffer_.clear();
    buffer_.reserve(N * values.size());
    for (const auto& row : values) buffer_.insert(buffer_.end(), row.begin(), row.end());
    static const double empty = 0;
    return buffer_.empty() ? &empty : buffer_.data();
  }

  std::unique_ptr<fsim_world, decltype(&fsim_world_free)> value_;
  std::vector<double> buffer_;
};

}  // namespace fleetsim
