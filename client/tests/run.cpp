#include "codec.hpp"

#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace fleetsim::core;

Json scan_json(const Scan& scan) {
  std::vector<uint8_t> ranges;
  ranges.reserve(8 * scan.ranges.size());
  for (const auto range : scan.ranges) {
    uint64_t bits = 0;
    std::memcpy(&bits, &range, sizeof(bits));
    for (unsigned i = 0; i < 8; ++i) {
      ranges.push_back(static_cast<uint8_t>(bits >> (8 * i)));
    }
  }
  return {{"angle_min", scan.angle_min}, {"angle_max", scan.angle_max},
    {"angle_increment", scan.angle_increment}, {"range_min", scan.range_min},
    {"range_max", scan.range_max}, {"ranges", Json::binary(std::move(ranges))}};
}

Json observation_json(const Observation& observation) {
  Json robots = Json::object();
  for (const auto& robot : observation.robots) {
    robots[robot.id] = {{"pose", robot.pose}, {"velocity", robot.velocity},
      {"terminated_this_step", robot.terminated_this_step}, {"active", robot.active},
      {"scan", scan_json(robot.scan)}};
  }
  Json doors = Json::object();
  for (const auto& door : observation.doors) {
    doors[door.id] = {{"state", door_state_name(door.state)}, {"fraction", door.fraction},
      {"blocked", door.blocked}};
  }
  Json result = {{"seed", observation.seed}, {"step", observation.step}, {"time", observation.time},
    {"robots", std::move(robots)}, {"events", observation.events}, {"doors", std::move(doors)}};
  if (observation.pedestrians) {
    result["pedestrians"] = Json::object();
    for (const auto& pedestrian : *observation.pedestrians) {
      result["pedestrians"][pedestrian.id] = {{"pose", pedestrian.pose},
        {"velocity", pedestrian.velocity}, {"legs", pedestrian.legs}};
    }
  }
  if (observation.obstacles) {
    result["obstacles"] = Json::object();
    for (const auto& obstacle : *observation.obstacles) {
      result["obstacles"][obstacle.id] = {{"type", obstacle.type}, {"pose", obstacle.pose}};
    }
  }
  return result;
}

std::vector<double> values(const Json& array) {
  std::vector<double> out;
  for (const auto& value : array) {
    // JSON null lets the driver exercise validation of nonfinite API inputs.
    out.push_back(value.is_null() ? std::numeric_limits<double>::quiet_NaN() : value.get<double>());
  }
  return out;
}

Command door_command(const std::string& id, const std::string& name) {
  const auto command = name == "open" ? DoorCommand::open :
    (name == "close" ? DoorCommand::close : static_cast<DoorCommand>(0));
  return {TargetKind::door, id, command, std::nullopt};
}

// Doors are a map from ID to command, or a list of [ID, command] pairs that may repeat an ID.
std::vector<Command> commands(const Json& doors) {
  std::vector<Command> result;
  if (doors.is_array()) {
    for (const auto& pair : doors) {
      result.push_back(door_command(pair.at(0).get<std::string>(), pair.at(1).get<std::string>()));
    }
    return result;
  }
  for (auto entry = doors.begin(); entry != doors.end(); ++entry) {
    result.push_back(door_command(entry.key(), entry->get<std::string>()));
  }
  return result;
}

Json result_json(const Result& result) {
  return {{"status", status_name(result.status)}, {"message", result.message}};
}

Json run(const Json& scenario, const std::filesystem::path& directory, bool capture_requests) {
  LaunchOptions options;
  const auto path = [&](const Json& object, const char* key) {
    return directory / std::filesystem::u8path(object.at(key).get<std::string>());
  };
  if (scenario.contains("godot")) {
    options.godot = path(scenario, "godot");
  }
  if (scenario.contains("sim")) {
    options.sim = path(scenario, "sim");
  }
  options.startup_timeout = std::chrono::milliseconds(scenario.value("startup_timeout_ms", 60000));
  options.request_timeout = std::chrono::milliseconds(scenario.value("request_timeout_ms", 60000));
  std::unique_ptr<World> world;
  const auto launch = scenario.contains("endpoint") ?
    World::connect(scenario.at("endpoint").get<std::string>(), options.request_timeout, world) :
    World::launch(options, world);
  Json output = {{"launch", result_json(launch)}, {"operations", Json::array()}};
  if (!launch) {
    return output;
  }
  Json requests = Json::array();
  if (capture_requests) {
    world->set_request_hook([&](std::string_view bytes) {
      requests.push_back(Json::binary({bytes.begin(), bytes.end()}));
    });
  }
  const auto& input = scenario.at("config");
  Json config;
  auto result = config_from_files(path(input, "map"), path(input, "robot_spec"),
    input.contains("noise") ? path(input, "noise") : std::filesystem::path{}, config);
  if (result) {
    for (const char* key : {"robots", "physics_dt", "physics_steps_per_control", "pedestrians", "obstacles"}) {
      if (input.contains(key)) {
        config[key] = input.at(key);
      }
    }
    result = world->configure(config);
  }
  output["configure"] = result_json(result);
  Observation observation;
  if (result) {
    for (const auto& operation : scenario.at("operations")) {
      if (operation.at("type") == "reset") {
        ResetOptions reset;
        if (operation.contains("doors")) {
          reset.doors = operation.at("doors");
        }
        if (operation.contains("obstacles")) {
          reset.obstacles = operation.at("obstacles");
        }
        result = world->reset(operation.at("seed").get<uint64_t>(),
          values(operation.at("poses")), reset, observation);
      } else if (operation.at("type") == "step") {
        result = world->step(values(operation.at("actions")),
          commands(operation.value("doors", Json::object())), observation);
      } else {
        throw std::invalid_argument("Expected a reset or step operation");
      }
      auto entry = result_json(result);
      if (result) {
        entry["observation"] = observation_json(observation);
      }
      output["operations"].push_back(std::move(entry));
    }
  }
  world->set_request_hook({});
  world->close();
  if (capture_requests) {
    output["requests"] = std::move(requests);
  }
  return output;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3 || argc > 4 || (argc == 4 && std::string_view(argv[3]) != "--requests")) {
    std::cerr << "Usage: fleetsim_core_run SCENARIO.json OUTPUT.msgpack [--requests]\n";
    return 2;
  }
  try {
    const auto input_path = std::filesystem::u8path(argv[1]);
    std::ifstream input(input_path, std::ios::binary);
    if (!input) {
      throw std::runtime_error("Cannot open scenario");
    }
    const auto scenario = Json::parse(input);
    msgpack::sbuffer encoded;
    wire::encode(run(scenario, input_path.parent_path(), argc == 4), encoded);
    std::ofstream output(std::filesystem::u8path(argv[2]), std::ios::binary);
    output.write(encoded.data(), static_cast<std::streamsize>(encoded.size()));
    if (!output) {
      throw std::runtime_error("Cannot write result");
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
