#include <fleetsim/fleetsim.hpp>
#include <nlohmann/json.hpp>

#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>

namespace {
namespace fs = std::filesystem;
using Json = nlohmann::ordered_json;
using namespace fleetsim;

Json scan_json(Scan scan) {
  std::vector<uint8_t> bytes;
  bytes.reserve(8 * scan.ranges().size());
  for (double value : scan.ranges()) {
    uint64_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0; i < 8; ++i) bytes.push_back(static_cast<uint8_t>(bits >> (8 * i)));
  }
  return {{"angle_min", scan.angle_min()}, {"angle_max", scan.angle_max()},
    {"angle_increment", scan.angle_increment()}, {"range_min", scan.range_min()},
    {"range_max", scan.range_max()}, {"ranges", Json::binary(std::move(bytes))}};
}

Json observation_json(const Observation& value, bool observes_pedestrians) {
  Json robots = Json::object(), events = Json::array(), doors = Json::object();
  for (size_t i = 0; i < value.robot_count(); ++i) {
    const auto robot = value.robot(i);
    auto& row = robots[robot.id()] = {{"pose", robot.pose()}, {"velocity", robot.velocity()},
      {"terminated_this_step", robot.terminated_this_step()}, {"active", robot.active()},
      {"scan", scan_json(robot.scan())}};
    if (robot.has_sensed()) {
      row["sensed"] = {{"scan", scan_json(robot.sensed_scan())}, {"pose", robot.sensed_pose()},
        {"velocity", robot.sensed_velocity()}};
    }
  }
  for (size_t i = 0; i < value.event_count(); ++i) {
    events.push_back(Json::parse(value.event(i).json()));
  }
  constexpr const char* states[] = {"closed", "opening", "open", "closing"};
  for (size_t i = 0; i < value.door_count(); ++i) {
    const auto door = value.door(i);
    doors[door.id()] = {{"state", states[door.state()]}, {"fraction", door.fraction()},
      {"blocked", door.blocked()}};
  }
  Json output = {{"seed", value.seed()}, {"step", value.step()}, {"time", value.time()},
    {"robots", std::move(robots)}, {"events", std::move(events)}, {"doors", std::move(doors)}};
  const auto pedestrians = value.pedestrians();
  if (pedestrians.size() || observes_pedestrians) {
    auto& rows = output["pedestrians"] = Json::object();
    const auto poses = pedestrians.poses(), velocities = pedestrians.velocities(), legs = pedestrians.legs();
    for (size_t i = 0; i < pedestrians.size(); ++i) {
      rows[pedestrians.id(i)] = {{"pose", {poses[3 * i], poses[3 * i + 1], poses[3 * i + 2]}},
        {"velocity", {velocities[2 * i], velocities[2 * i + 1]}},
        {"legs", {{legs[4 * i], legs[4 * i + 1]}, {legs[4 * i + 2], legs[4 * i + 3]}}}};
    }
  }
  if (value.obstacle_count()) {
    auto& rows = output["obstacles"] = Json::object();
    for (size_t i = 0; i < value.obstacle_count(); ++i) {
      const auto obstacle = value.obstacle(i);
      rows[obstacle.id()] = {{"type", obstacle.type()}, {"pose", obstacle.pose()}};
    }
  }
  return output;
}

template <size_t N>
std::vector<std::array<double, N>> vectors(const Json& input, const char* error) {
  if (input.size() % N) throw Error(FSIM_INVALID_ARGUMENT, error);
  std::vector<std::array<double, N>> out(input.size() / N);
  for (size_t i = 0; i < input.size(); ++i) {
    const auto& value = input.at(i);
    out[i / N][i % N] = value.is_null() ? std::numeric_limits<double>::quiet_NaN() : value.get<double>();
  }
  return out;
}

void step(World& world, Observation& observation, const Json& operation) {
  std::vector<std::pair<std::string, std::string>> pairs;
  const auto doors = operation.value("doors", Json::object());
  if (doors.is_array()) {
    for (const auto& pair : doors) pairs.emplace_back(pair.at(0), pair.at(1));
  } else {
    for (auto it = doors.begin(); it != doors.end(); ++it) pairs.emplace_back(it.key(), it.value());
  }
  std::vector<fsim_command> commands;
  for (const auto& pair : pairs) {
    const auto command = pair.second == "open" ? FSIM_DOOR_OPEN : pair.second == "close" ? FSIM_DOOR_CLOSE : 0;
    commands.push_back({sizeof(fsim_command), FSIM_TARGET_DOOR, pair.first.c_str(), command, nullptr});
  }
  world.step(vectors<2>(operation.at("actions"), "Expected two action values per configured robot"),
    observation, commands);
}

template <typename Call>
Json result(Call call) {
  try {
    call();
    return {{"status", "ok"}, {"message", ""}};
  } catch (const Error& error) {
    return {{"status", error.name()}, {"message", error.what()}};
  }
}

Json run(const Json& scenario, const fs::path& directory) {
  const auto path = [&](const Json& input, const char* key) {
    return directory / fs::u8path(input.at(key).get<std::string>());
  };
  const auto godot = scenario.contains("godot") ? path(scenario, "godot").u8string() : std::string{};
  const auto sim = scenario.contains("sim") ? path(scenario, "sim").u8string() : std::string{};
  fsim_launch_options options{};
  options.struct_size = sizeof(options);
  options.godot_path = godot.empty() ? nullptr : godot.c_str();
  options.sim_path = sim.empty() ? nullptr : sim.c_str();
  options.startup_timeout_ms = scenario.value("startup_timeout_ms", 60000u);
  options.request_timeout_ms = scenario.value("request_timeout_ms", 60000u);
  std::optional<World> world;
  Json output = {{"launch", result([&] {
    world.emplace(scenario.contains("endpoint") ?
      World::connect(scenario.at("endpoint"), options.request_timeout_ms) : World::launch(&options));
  })}, {"operations", Json::array()}};
  if (!world) return output;

  std::optional<Recorder> recorder;
  const auto attach = [&](const Json& input) {
    const auto keep = input.value("keep", std::string("all"));
    if (keep != "all" && keep != "incidents") {
      throw Error(FSIM_INVALID_ARGUMENT, "Expected all or incidents for recorder keep");
    }
    const fsim_recorder_options options{sizeof(fsim_recorder_options),
      keep == "all" ? FSIM_KEEP_ALL : FSIM_KEEP_INCIDENTS, input.value("include_scans", false)};
    recorder.emplace(Recorder::open(path(input, "directory"), &options));
    world->attach_recorder(*recorder);
  };
  if (scenario.contains("recorder")) {
    output["recorder"] = result([&] { attach(scenario.at("recorder")); });
    if (output["recorder"]["status"] != "ok") {
      output["close"] = result([&] { world->close(); });
      return output;
    }
  }
  bool observes_pedestrians = false;
  const auto configure = [&](const Json& input) {
    const bool noise_file = input.contains("noise") && input.at("noise").is_string();
    auto config = Config::from_files(path(input, "map"), path(input, "robot_spec"),
      noise_file ? path(input, "noise") : fs::path{}, input.at("robots").get<std::vector<std::string>>());
    Json patch = Json::object();
    for (const char* key : {"physics_dt", "physics_steps_per_control", "pedestrians", "obstacles", "noise"}) {
      if (input.contains(key) && (std::string_view(key) != "noise" || !noise_file)) patch[key] = input.at(key);
    }
    if (!patch.empty()) config.merge(patch.dump());
    world->configure(config);
    observes_pedestrians = input.contains("pedestrians") && input.at("pedestrians").is_object() &&
      input.at("pedestrians").value("observe", false);
  };
  output["configure"] = result([&] { configure(scenario.at("config")); });
  Observation observation;
  if (output["configure"]["status"] == "ok") {
    for (const auto& operation : scenario.at("operations")) {
      const auto& type = operation.at("type");
      auto entry = result([&] {
        if (type == "reset") {
          const auto doors = operation.value("doors", Json()).dump();
          const auto obstacles = operation.value("obstacles", Json()).dump();
          const fsim_reset_options reset{sizeof(fsim_reset_options),
            operation.contains("doors") ? doors.c_str() : nullptr,
            operation.contains("obstacles") ? obstacles.c_str() : nullptr};
          world->reset(operation.at("seed"),
            vectors<3>(operation.at("poses"), "Expected three pose values per configured robot"), observation, &reset);
        } else if (type == "step") {
          step(*world, observation, operation);
        } else if (type == "configure") {
          configure(operation.at("config"));
        } else if (type == "attach_recorder") {
          attach(operation.at("recorder"));
        } else if (type == "mark" || type == "close_recorder" || type == "recorder_status") {
          if (!recorder) throw Error(FSIM_INVALID_STATE, "No recorder");
          if (type == "mark") {
            const auto robot = operation.contains("robot") && !operation.at("robot").is_null()
              ? std::optional<std::string>(operation.at("robot").get<std::string>()) : std::nullopt;
            const auto data = operation.value("data", Json::object()).dump();
            recorder->mark(operation.at("label"), robot ? robot->c_str() : nullptr, data.c_str());
          } else if (type == "close_recorder") {
            recorder->close();
          } else {
            recorder->status();
          }
        } else {
          throw std::invalid_argument("Unrecognized scenario operation");
        }
      });
      if (entry["status"] == "ok" && (type == "step" || type == "reset")) {
        entry["observation"] = observation_json(observation, observes_pedestrians);
      }
      output["operations"].push_back(std::move(entry));
    }
  }
  output["close"] = result([&] { world->close(); });
  return output;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: fleetsim_abi_run SCENARIO.json OUTPUT.msgpack\n";
    return 2;
  }
  try {
    const auto source = fs::u8path(argv[1]);
    std::ifstream input(source, std::ios::binary);
    const auto scenario = Json::parse(input);
    const auto bytes = Json::to_msgpack(run(scenario, source.parent_path()));
    std::ofstream output(fs::u8path(argv[2]), std::ios::binary);
    output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!output) throw std::runtime_error("Cannot write result");
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
