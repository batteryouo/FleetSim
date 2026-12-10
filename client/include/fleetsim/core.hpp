#pragma once

#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fleetsim::core {

using Json = nlohmann::ordered_json;

enum class Status {
  ok = 0,
  invalid_argument,
  invalid_state,
  step_mismatch,
  unsupported,
  internal,
  protocol_version,
  malformed,
  io,
  timeout,
  process,
  null_argument
};

std::string_view status_name(Status status) noexcept;

struct Result {
  Status status = Status::ok;
  std::string message;
  explicit operator bool() const noexcept { return status == Status::ok; }
};

struct Scan {
  double angle_min;
  double angle_max;
  double angle_increment;
  double range_min;
  double range_max;
  std::vector<double> ranges;
};

struct RobotObservation {
  std::string id;
  std::array<double, 3> pose;
  std::array<double, 2> velocity;
  bool active;
  bool terminated_this_step;
  Scan scan;
  bool has_sensed = false;
  Scan sensed_scan{};
  std::array<double, 3> sensed_pose{};
  std::array<double, 2> sensed_velocity{};
};

struct PedestrianObservation {
  std::string id;
  std::array<double, 3> pose;
  std::array<double, 2> velocity;
  std::array<std::array<double, 2>, 2> legs;
};

enum class DoorState { closed, opening, open, closing };
std::string_view door_state_name(DoorState state) noexcept;

struct DoorObservation {
  std::string id;
  DoorState state;
  double fraction;
  bool blocked;
};

struct ObstacleObservation {
  std::string id;
  std::string type;
  std::array<double, 3> pose;
};

struct Observation {
  uint64_t seed = 0;
  uint64_t step = 0;
  double time = 0;
  std::vector<RobotObservation> robots;
  std::vector<Json> events;
  std::optional<std::vector<PedestrianObservation>> pedestrians;
  std::vector<DoorObservation> doors;
  std::optional<std::vector<ObstacleObservation>> obstacles;
};

struct ResetOptions {
  std::optional<Json> doors;
  std::optional<Json> obstacles;
};

enum class TargetKind { door = 1 };
enum class DoorCommand { open = 1, close = 2 };

struct Command {
  TargetKind target_kind;
  std::string target_id;
  DoorCommand command;
  std::optional<std::string> params_json;
};

struct LaunchOptions {
  std::filesystem::path godot;
  std::filesystem::path sim;
  std::string bind = "127.0.0.1";
  std::chrono::milliseconds startup_timeout{60000};
  std::chrono::milliseconds request_timeout{60000};
  std::chrono::milliseconds stop_timeout{10000};
  // The World's standard output and error, kept after the World is gone. Empty: a temporary file.
  std::filesystem::path log;
};

Result config_from_files(const std::filesystem::path& map, const std::filesystem::path& robot_spec,
                         const std::filesystem::path& noise, Json& config);
// The movable entries of an obstacle catalog YAML, keyed by ID, for the configure option `obstacles.catalog`.
// Static entries are skipped. Part geometry is checked by the World at configure.
Result load_catalog(const std::filesystem::path& path, Json& catalog);

enum class AnnotationKind { point = 1, door, zone, other };

// Typed fields that do not apply to the kind stay empty or zero; `json` holds the whole item.
struct Annotation {
  std::string id;
  AnnotationKind kind = AnnotationKind::other;
  std::optional<std::string> label;
  std::optional<std::string> room;
  std::array<double, 2> center{};
  std::array<double, 2> size{};
  double yaw = 0;
  double width = 0;
  bool has_nav_point = false;
  std::array<double, 2> nav_point{};
  bool has_motion = false;
  std::string json;
};

struct Primitive {
  std::string id;
  std::array<double, 2> center{};
  std::array<double, 2> size{};
  double yaw = 0;
  double z_min = 0;
  double z_max = 0;
  std::optional<std::string> kind;
  bool lidar_transparent = false;
  std::string json;
};

// A compiled map in REP-103 metres and radians. It is immutable, so several threads may read it at once.
class Map {
public:
  static Result load(const std::filesystem::path& path, std::shared_ptr<const Map>& out);
  static Result build(const Json& map, std::shared_ptr<const Map>& out);

  const std::string& id() const noexcept { return id_; }
  uint32_t version() const noexcept { return version_; }
  const std::vector<Annotation>& annotations() const noexcept { return annotations_; }
  // Indices into annotations() of one kind, in compiled order.
  const std::vector<size_t>& indices(AnnotationKind kind) const noexcept;
  const std::vector<Primitive>& primitives() const noexcept { return primitives_; }
  const Annotation* find(std::string_view id) const noexcept;
  const Primitive* find_primitive(std::string_view id) const noexcept;

private:
  Map() = default;
  std::string id_;
  uint32_t version_ = 0;
  std::vector<Annotation> annotations_;
  std::array<std::vector<size_t>, 4> kinds_;
  std::vector<Primitive> primitives_;
  std::map<std::string, size_t, std::less<>> annotation_ids_;
  std::map<std::string, size_t, std::less<>> primitive_ids_;
};

enum class RecordingKeep { all, incidents };

struct RecorderOptions {
  RecordingKeep keep = RecordingKeep::all;
  bool include_scans = false;
};

class EpisodeRecorder {
public:
  static Result open(const std::filesystem::path& directory, const RecorderOptions& options,
                     std::shared_ptr<EpisodeRecorder>& out);
  ~EpisodeRecorder();
  EpisodeRecorder(const EpisodeRecorder&) = delete;
  EpisodeRecorder& operator=(const EpisodeRecorder&) = delete;

  Result mark(std::string_view label, const std::optional<std::string>& robot,
              const Json& data = Json::object());
  const Result& status() const noexcept;
  Result close();

private:
  friend class World;
  struct Impl;
  explicit EpisodeRecorder(std::unique_ptr<Impl> impl);
  bool claim();
  void release() noexcept;
  bool configured() const;
  bool recording() const;
  Result configure(const Json& request, const Json& noise);
  Result observe(const Json& request, const Json& reply, bool reset);
  std::unique_ptr<Impl> impl_;
};

class World {
public:
  using RequestHook = std::function<void(std::string_view)>;

  static Result launch(const LaunchOptions& options, std::unique_ptr<World>& out);
  static Result connect(std::string_view endpoint, std::chrono::milliseconds timeout,
                        std::unique_ptr<World>& out);

  ~World();
  World(const World&) = delete;
  World& operator=(const World&) = delete;

  Result configure(const Json& config);
  Result reset(uint64_t seed, const std::vector<double>& poses, const ResetOptions& options,
               Observation& out);
  Result step(const std::vector<double>& actions, const std::vector<Command>& commands,
              Observation& out);
  Result attach_recorder(const std::shared_ptr<EpisodeRecorder>& recorder);
  // The map of the last successful configure, built on the first request after it.
  Result map(std::shared_ptr<const Map>& out) const;
  Result close();
  bool connected() const noexcept;
  size_t robot_count() const noexcept;
  std::string server_log() const;

  // The byte view is valid only during the callback. Do not reenter the World from the callback.
  void set_request_hook(RequestHook hook);

private:
  struct Impl;
  explicit World(std::unique_ptr<Impl> impl);

  std::unique_ptr<Impl> impl_;
};

}  // namespace fleetsim::core
