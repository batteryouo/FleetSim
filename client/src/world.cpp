#include "codec.hpp"
#include "noise.hpp"
#include "process.hpp"
#include "recording.hpp"
#include "transport.hpp"
#include "yaml.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>
#include <utility>

namespace fleetsim::core {
namespace {

bool finite(const double* values, size_t count) {
  return std::all_of(values, values + count, [](double value) { return std::isfinite(value); });
}

Result invalid(std::string message) {
  return {Status::invalid_argument, std::move(message)};
}

Json load_json(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::ios_base::failure("Cannot read " + path.u8string());
  }
  return Json::parse(file);
}

}  // namespace

struct World::Impl {
  Transport transport;
  std::unique_ptr<WorldProcess> process;
  std::chrono::milliseconds stop_timeout{0};
  RequestHook hook;
  msgpack::sbuffer encoded;
  std::string received;
  std::vector<std::string> robots;
  bool in_episode = false;
  Observation current;
  Observation pending;
  std::optional<NoiseModel> noise;
  std::shared_ptr<EpisodeRecorder> recorder;
  bool mask_pedestrians = false;
  bool mask_obstacles = false;
  bool closed = false;
  // The map JSON of the last successful configure until the first map request builds `map` from it.
  std::optional<Json> map_source;
  std::shared_ptr<const Map> map;

  void detach_recorder() noexcept {
    recorder->release();
    recorder.reset();
  }

  Result request(const Json& message, std::string_view type, msgpack::object_handle& reply) {
    try {
      wire::encode(message, encoded);
    } catch (const std::invalid_argument& error) {
      return invalid(error.what());
    }
    const std::string_view bytes(encoded.data(), encoded.size());
    if (hook) {
      hook(bytes);
    }
    if (auto result = transport.request(bytes, received); !result) {
      return result;
    }
    return wire::decode(received, type, reply);
  }

  Result observe(const Json& message, std::string_view type, uint64_t seed, Observation& out) {
    const bool resetting = type == "reset";
    if (resetting && recorder && recorder->status() && !recorder->configured()) {
      return {Status::invalid_state, "The recorder was attached after configure; configure the World again"};
    }
    msgpack::object_handle reply;
    if (auto result = request(message, type, reply); !result) {
      return result;
    }
    Json recorded_reply;
    try {
      wire::observation(reply.get(), robots, resetting ? nullptr : &current, pending);
      const auto step = resetting ? 0 : current.step + 1;
      if (pending.step != step || pending.seed != seed) {
        return {Status::malformed, "Unexpected seed or step in World observation"};
      }
      if (recorder && recorder->status() && (resetting || recorder->recording())) {
        recorded_reply = wire::to_json(reply.get());
      }
    } catch (const std::invalid_argument& error) {
      return {Status::malformed, error.what()};
    }
    if (mask_pedestrians) pending.pedestrians.reset();
    if (mask_obstacles) pending.obstacles.reset();
    if (noise) noise->apply(resetting ? nullptr : &current, pending);
    out = pending;
    std::swap(current, pending);
    in_episode = true;
    if (!recorded_reply.is_null()) recorder->observe(message, recorded_reply, resetting);
    return {};
  }
};

Result config_from_files(const std::filesystem::path& map, const std::filesystem::path& robot_spec,
                         const std::filesystem::path& noise, Json& config) {
  try {
    Json result = Json::object();
    result["map"] = load_json(map);
    result["robot_spec"] = load_json(robot_spec);
    if (!noise.empty()) {
      result["noise"] = load_noise_file(noise);
    }
    config = std::move(result);
    return {};
  } catch (const std::ios_base::failure& error) {
    return {Status::io, error.what()};
  } catch (const Json::exception& error) {
    return invalid(error.what());
  } catch (const std::invalid_argument& error) {
    return invalid(error.what());
  }
}

namespace {
// Throws std::invalid_argument naming the first non-finite number, such as entries[0].parts[1].yaw.
void require_finite(const Json& value, const std::string& path) {
  if (value.is_number_float() && !std::isfinite(value.get<double>())) {
    throw std::invalid_argument("Obstacle catalog numbers must be finite: " + path);
  }
  if (value.is_object()) {
    for (auto it = value.begin(); it != value.end(); ++it) {
      require_finite(*it, path.empty() ? it.key() : path + "." + it.key());
    }
  } else if (value.is_array()) {
    for (size_t i = 0; i < value.size(); ++i) require_finite(value[i], path + "[" + std::to_string(i) + "]");
  }
}
}  // namespace

Result load_catalog(const std::filesystem::path& path, Json& catalog) {
  try {
    const Json source = load_yaml_file(path, "obstacle catalog");
    require_finite(source, "");
    const auto version = source.is_object() ? source.find("version") : source.end();
    if (!source.is_object() || version == source.end() || !version->is_number_integer() || *version != 1) {
      return invalid("Unsupported obstacle catalog version");
    }
    const auto entries = source.find("entries");
    if (entries == source.end() || !entries->is_array()) return invalid("Obstacle catalog entries must be a list");
    Json result = Json::object();
    std::set<std::string> seen;
    for (const auto& entry : *entries) {
      const auto id = entry.is_object() ? entry.find("id") : entry.end();
      if (id == entry.end() || !id->is_string()) return invalid("Every catalog entry needs a string id");
      const auto& name = id->get_ref<const std::string&>();
      if (!seen.insert(name).second) return invalid("Duplicate catalog id: " + name);
      const auto kind = entry.find("kind");
      if (kind == entry.end() || (*kind != "static" && *kind != "movable")) {
        return invalid("Catalog entry " + name + " kind must be static or movable");
      }
      if (*kind != "movable") continue;
      if (!entry.contains("parts") || !entry.contains("lidar_transparent")) {
        return invalid("Catalog entry " + name + " needs parts and lidar_transparent");
      }
      result[name] = {{"parts", entry.at("parts")}, {"lidar_transparent", entry.at("lidar_transparent")}};
    }
    catalog = std::move(result);
    return {};
  } catch (const std::ios_base::failure& error) {
    return {Status::io, error.what()};
  } catch (const std::invalid_argument& error) {
    return invalid(error.what());
  }
}

World::World(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

World::~World() {
  impl_->hook = {};
  try {
    close();
  } catch (...) {
  }
}

Result World::launch(const LaunchOptions& options, std::unique_ptr<World>& out) {
  auto impl = std::make_unique<Impl>();
  impl->process = std::make_unique<WorldProcess>();
  impl->stop_timeout = options.stop_timeout;
  std::string endpoint;
  if (auto result = impl->process->start(options, endpoint); !result) {
    return result;
  }
  if (auto result = impl->transport.connect(endpoint, options.request_timeout); !result) {
    return result;
  }
  out.reset(new World(std::move(impl)));
  return {};
}

Result World::connect(std::string_view endpoint, std::chrono::milliseconds timeout,
                      std::unique_ptr<World>& out) {
  auto impl = std::make_unique<Impl>();
  if (auto result = impl->transport.connect(endpoint, timeout); !result) {
    return result;
  }
  out.reset(new World(std::move(impl)));
  return {};
}

Result World::configure(const Json& config) {
  if (!impl_->transport.open()) {
    return {Status::io, "The transport is closed"};
  }
  auto message = wire::request("configure");
  std::vector<std::string> ids;
  std::optional<NoiseModel> noise;
  try {
    if (!config.is_object()) {
      return invalid("Configuration must be a JSON object");
    }
    const auto& spec = config.at("robot_spec");
    const auto spec_id = spec.at("id").get<std::string>();
    const auto& robots = config.at("robots");
    if (!robots.is_array()) {
      return invalid("robots must be an array of IDs");
    }
    const auto dt = config.value("physics_dt", Json(0.01));
    if (!dt.is_number() || !std::isfinite(dt.get<double>())) {
      return invalid("physics_dt must be a finite number");
    }
    const auto steps = config.value("physics_steps_per_control", Json(10));
    const bool valid_steps = steps.is_number_unsigned() ?
      steps.get<uint64_t>() > 0 && steps.get<uint64_t>() <= INT64_MAX :
      steps.is_number_integer() && steps.get<int64_t>() > 0;
    if (!valid_steps) {
      return invalid("physics_steps_per_control must be a positive integer");
    }
    message["map"] = config.at("map");
    message["robot_specs"] = Json{{spec_id, spec}};
    message["robots"] = Json::array();
    ids.reserve(robots.size());
    for (const auto& robot : robots) {
      ids.push_back(robot.get<std::string>());
      message["robots"].push_back(Json{{"id", ids.back()}, {"spec", spec_id}});
    }
    message["physics_dt"] = dt.get<double>();
    message["physics_steps_per_control"] = steps;
    for (const char* key : {"pedestrians", "obstacles"}) {
      if (const auto entry = config.find(key); entry != config.end() && !entry->is_null()) {
        message[key] = *entry;
      }
    }
    if (const auto spec = config.find("noise"); spec != config.end() && !spec->is_null()) {
      noise.emplace(validate_noise(*spec), dt.get<double>() * steps.get<double>());
    }
  } catch (const Json::exception& error) {
    return invalid(error.what());
  } catch (const std::invalid_argument& error) {
    return invalid(error.what());
  }
  msgpack::object_handle reply;
  const bool recording = impl_->recorder && impl_->recorder->status();
  const auto sent = recording ? recording_detail::observed_configure(message) : message;
  if (auto result = impl_->request(sent, "configure", reply); !result) {
    return result;
  }
  try {
    wire::configured_robots(reply.get(), ids);
  } catch (const std::invalid_argument& error) {
    return {Status::malformed, error.what()};
  }
  impl_->robots = std::move(ids);
  impl_->in_episode = false;
  impl_->noise = std::move(noise);
  impl_->mask_pedestrians = recording && recording_detail::hides(message, "pedestrians");
  impl_->mask_obstacles = recording && recording_detail::hides(message, "obstacles");
  if (recording) {
    const Json canonical = impl_->noise ? impl_->noise->spec() : Json(nullptr);
    impl_->recorder->configure(message, canonical);
  }
  impl_->map_source = std::move(message["map"]);
  impl_->map.reset();
  return {};
}

Result World::reset(uint64_t seed, const std::vector<double>& poses, const ResetOptions& options,
                    Observation& out) {
  if (!impl_->transport.open()) {
    return {Status::io, "The transport is closed"};
  }
  if (seed > INT64_MAX) {
    return invalid("seed must be an integer in [0, 2**63 - 1]");
  }
  if (poses.size() != impl_->robots.size() * 3) {
    return invalid("Expected three pose values per configured robot");
  }
  if (!poses.empty() && !finite(poses.data(), poses.size())) {
    return invalid("Poses must contain finite numbers");
  }
  auto message = wire::request("reset");
  message["seed"] = seed;
  auto& values = message["poses"] = Json::object();
  for (size_t i = 0; i < impl_->robots.size(); ++i) {
    values[impl_->robots[i]] = {poses[3 * i], poses[3 * i + 1], poses[3 * i + 2]};
  }
  if (options.doors) {
    message["doors"] = *options.doors;
  }
  if (options.obstacles) {
    message["obstacles"] = *options.obstacles;
  }
  return impl_->observe(message, "reset", seed, out);
}

Result World::step(const std::vector<double>& actions, const std::vector<Command>& commands,
                   Observation& out) {
  if (!impl_->transport.open()) {
    return {Status::io, "The transport is closed"};
  }
  if (!impl_->in_episode) {
    return {Status::invalid_state, "Reset the World before stepping"};
  }
  if (std::none_of(impl_->current.robots.begin(), impl_->current.robots.end(),
      [](const auto& robot) { return robot.active; })) {
    return {Status::invalid_state, "Every robot has terminated; reset the World"};
  }
  if (actions.size() != impl_->robots.size() * 2) {
    return invalid("Expected two action values per configured robot");
  }
  auto message = wire::request("step");
  message["step"] = impl_->current.step;
  auto& values = message["actions"] = Json::object();
  for (size_t i = 0; i < impl_->robots.size(); ++i) {
    if (impl_->current.robots[i].active) {
      const auto* action = actions.data() + 2 * i;
      if (!finite(action, 2)) {
        return invalid("Active robot actions must contain finite numbers");
      }
      values[impl_->robots[i]] = {action[0], action[1]};
    }
  }
  if (!commands.empty()) {
    auto& doors = message["doors"] = Json::object();
    for (const auto& command : commands) {
      if (command.target_kind != TargetKind::door ||
          (command.command != DoorCommand::open && command.command != DoorCommand::close) ||
          command.params_json.has_value()) {
        return invalid("Expected a door open or close command without parameters");
      }
      if (doors.contains(command.target_id)) {
        return invalid("More than one command for door " + command.target_id);
      }
      doors[command.target_id] = command.command == DoorCommand::open ? "open" : "close";
    }
  }
  return impl_->observe(message, "step", impl_->current.seed, out);
}

Result World::attach_recorder(const std::shared_ptr<EpisodeRecorder>& recorder) {
  if (!recorder) return {Status::null_argument, "Expected a recorder"};
  if (!impl_->transport.open()) return {Status::io, "The transport is closed"};
  if (impl_->recorder || !recorder->claim()) {
    return {Status::invalid_state, "The World or recorder is already attached"};
  }
  impl_->recorder = recorder;
  return {};
}

Result World::map(std::shared_ptr<const Map>& out) const {
  if (!impl_->transport.open()) return {Status::io, "The transport is closed"};
  if (!impl_->map) {
    if (!impl_->map_source) return {Status::invalid_state, "Configure the World before reading its map"};
    if (auto result = Map::build(*impl_->map_source, impl_->map); !result) return result;
    impl_->map_source.reset();
  }
  out = impl_->map;
  return {};
}

Result World::close() {
  if (impl_->closed) return {Status::io, "The transport is closed"};
  impl_->closed = true;
  const bool was_open = impl_->transport.open();
  // A launched World that already exited cannot reply, so the close request is skipped.
  if (impl_->transport.open() && (!impl_->process || !impl_->process->exited())) {
    try {
      msgpack::object_handle reply;
      impl_->request(wire::request("close"), "close", reply);
    } catch (...) {
      // Cleanup must also work if a request hook or allocation fails.
    }
  }
  impl_->transport.close();
  if (impl_->process) {
    impl_->process->stop(impl_->stop_timeout);
  }
  if (impl_->recorder) {
    auto result = impl_->recorder->close();
    impl_->detach_recorder();
    if (!result) return result;
  }
  return was_open ? Result{} : Result{Status::io, "The transport is closed"};
}

bool World::connected() const noexcept {
  return impl_->transport.open();
}

size_t World::robot_count() const noexcept {
  return impl_->robots.size();
}

std::string World::server_log() const {
  return impl_->process ? impl_->process->log() : std::string{};
}

void World::set_request_hook(RequestHook hook) {
  impl_->hook = std::move(hook);
}

}  // namespace fleetsim::core
