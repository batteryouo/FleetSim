#include <fleetsim/fleetsim.hpp>

#include <cstdlib>
#include <cstring>
#include <future>
#include <iostream>

namespace {

std::vector<double> episode(const std::filesystem::path& map, const std::filesystem::path& spec,
                            const std::filesystem::path& noise) {
  auto world = fleetsim::World::launch();
  world.configure(fleetsim::Config::from_files(map, spec, noise, {"r0", "r1"}));
  auto observation = world.reset(7, {{1, 0, 0}, {2, 4, 1.5}});
  std::vector<fleetsim::Action> actions{{0.5, 0.1}, {0.3, -0.2}};
  const auto rejected = [&](const fleetsim::Command& command) {
    try {
      world.step(actions, observation, {command});
    } catch (const fleetsim::Error& error) {
      return error.code() == FSIM_INVALID_ARGUMENT && observation.step() == 0;
    }
    return false;
  };
  if (!rejected(fleetsim::Command::open_door(std::string("north1_door\0x", 13))) ||
      !rejected(fleetsim::Command(FSIM_TARGET_DOOR + 100, "north1_door", FSIM_DOOR_OPEN)) ||
      !rejected(fleetsim::Command(FSIM_TARGET_DOOR, "north1_door", FSIM_DOOR_OPEN, "{\"x\":1}"))) {
    throw std::runtime_error("A malformed command was accepted");
  }
  world.step(actions, observation, {fleetsim::Command::open_door("north1_door")});
  fleetsim::Span<const double> ranges = observation.robot(0).scan().ranges();
  if (ranges.size() != 400 || observation.step() != 1 || !observation.robot(0).has_sensed()) {
    throw std::runtime_error("Unexpected example observation");
  }
  if (observation.door_count() != 1 || observation.door(0).id() != "north1_door" ||
      observation.door(0).state() != FSIM_DOOR_OPENING) {
    throw std::runtime_error("The door did not start opening");
  }
  std::vector<double> output;
  for (unsigned i = 0; i < 25; ++i) {
    output.push_back(observation.time());
    if (observation.robot_count() != 2 || observation.event_count() != 0) {
      throw std::runtime_error("Unexpected trajectory");
    }
    for (size_t j = 0; j < observation.robot_count(); ++j) {
      const auto robot = observation.robot(j);
      const auto pose = robot.pose(), sensed_pose = robot.sensed_pose();
      const auto velocity = robot.velocity(), sensed_velocity = robot.sensed_velocity();
      output.insert(output.end(), pose.begin(), pose.end());
      output.insert(output.end(), velocity.begin(), velocity.end());
      output.insert(output.end(), sensed_pose.begin(), sensed_pose.end());
      output.insert(output.end(), sensed_velocity.begin(), sensed_velocity.end());
      const auto scan = robot.scan().ranges(), sensed_scan = robot.sensed_scan().ranges();
      output.insert(output.end(), scan.begin(), scan.end());
      output.insert(output.end(), sensed_scan.begin(), sensed_scan.end());
    }
    world.step(actions, observation);
  }
  world.close();
  return output;
}
}  // namespace

// Usage: fleetsim_cpp_test catalog CATALOG_YAML
//        fleetsim_cpp_test example|threads MAP SPEC NOISE
int main(int argc, char** argv) {
  if (argc == 3 && std::string_view(argv[1]) == "catalog") {
    try {
      const auto catalog = fleetsim::Config::load_catalog(argv[2]);
      if (catalog.find("\"iv_pole\":{\"parts\":") == std::string::npos ||
          catalog.find("handrail") != std::string::npos) {
        throw std::runtime_error("Unexpected catalog: " + catalog);
      }
      fleetsim::Config::load_catalog("missing-catalog-for-cpp-case.yaml");
      throw std::runtime_error("A missing catalog was accepted");
    } catch (const fleetsim::Error& error) {
      if (error.code() == FSIM_IO) return 0;
      std::cerr << error.what() << '\n';
      return 1;
    } catch (const std::exception& error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
  }
  if (!std::getenv("GODOT_BIN") || !*std::getenv("GODOT_BIN")) {
    std::cout << "Set GODOT_BIN to run the C++ World test\n";
    return 77;
  }
  if (argc != 5) return 2;
  try {
    const auto run = [&] { return episode(argv[2], argv[3], argv[4]); };
    if (std::string_view(argv[1]) == "example") {
      run();
    } else if (std::string_view(argv[1]) == "threads") {
      auto future = std::async(std::launch::async, run);
      const auto a = run(), b = future.get();
      if (a.size() != b.size() || std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) != 0) {
        throw std::runtime_error("Independent Worlds returned different trajectories");
      }
    } else {
      return 2;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
