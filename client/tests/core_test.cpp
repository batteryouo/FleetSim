#include "codec.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
using namespace fleetsim::core;
using namespace std::chrono_literals;

void check(bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void codec_test() {
  msgpack::sbuffer bytes;
  wire::encode(Json::parse(R"({"z":1e0,"n":-33,"a":128,"b":true,"null":null})"), bytes);
  constexpr char expected[] = "\x85\xa1z\xcb\x3f\xf0\0\0\0\0\0\0"
    "\xa1n\xd0\xdf\xa1" "a\xcc\x80\xa1" "b\xc3\xa4null\xc0";
  check(std::string_view(bytes.data(), bytes.size()) == std::string_view(expected, sizeof(expected) - 1),
    "Unexpected MessagePack key order or number encoding");

  msgpack::object_handle reply;
  auto malformed = wire::decode("\xc1", "reset", reply);
  check(malformed.status == Status::malformed, "Invalid MessagePack must be malformed");
  auto error = wire::request("error");
  error["code"] = "invalid_argument";
  error["message"] = "Unknown door: missing";
  wire::encode(error, bytes);
  const auto rejected = wire::decode({bytes.data(), bytes.size()}, "step", reply);
  check(rejected.status == Status::invalid_argument && rejected.message == "Unknown door: missing",
    "World error mapping lost the status or message");
  error["protocol"] = 4;
  wire::encode(error, bytes);
  check(wire::decode({bytes.data(), bytes.size()}, "step", reply).status == Status::protocol_version,
    "Unsupported protocol version was accepted");

  auto observation = wire::request("reset");
  observation.update(Json::parse(R"({"seed":1,"step":0,"time":0.0,"events":[],
    "robots":{"r":{"pose":[0,0,0],"velocity":[0,0],"terminated":false,"scan":{
      "angle_min":0.0,"angle_max":0.0,"angle_increment":0.0,"range_min":0.0,"range_max":1.0}}}})"));
  auto& ranges = observation["robots"]["r"]["scan"]["ranges"];
  ranges = Json::binary({0, 0, 0, 0, 0, 0, 0, 128, 0, 0, 0, 0, 0, 0, 240, 127});
  wire::encode(observation, bytes);
  check(static_cast<bool>(wire::decode({bytes.data(), bytes.size()}, "reset", reply)), "Valid reply rejected");
  Observation decoded;
  wire::observation(reply.get(), {"r"}, nullptr, decoded);
  const auto& scan = decoded.robots[0].scan.ranges;
  check(scan.size() == 2 && scan[0] == 0 && std::signbit(scan[0]) &&
    std::isinf(scan[1]) && scan[1] > 0, "Little-endian scan values changed");
  ranges = Json::binary({0});
  wire::encode(observation, bytes);
  check(static_cast<bool>(wire::decode({bytes.data(), bytes.size()}, "reset", reply)), "Invalid reply envelope");
  try {
    wire::observation(reply.get(), {"r"}, nullptr, decoded);
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("Misaligned scan buffer was accepted");
}

void startup_test(const std::filesystem::path& executable) {
  LaunchOptions options;
  options.godot = executable.parent_path() / "missing-godot-for-client-test";
  options.startup_timeout = 200ms;
  std::unique_ptr<World> world;
  check(World::launch(options, world).status == Status::process && !world,
    "Missing Godot executable must report a process failure");
  options.godot = executable;
  const auto result = World::launch(options, world);
  check(result.status == Status::timeout && !world, "A process that never publishes must time out");
  check(result.message.find("test startup log") != std::string::npos, "The startup log was lost");
}

void close_test(const std::filesystem::path& executable) {
  LaunchOptions options;
  options.godot = executable;
  options.sim = executable.parent_path() / "publish-and-exit";
  options.request_timeout = 5s;
  std::unique_ptr<World> world;
  check(static_cast<bool>(World::launch(options, world)), "The fake World did not start");
  std::this_thread::sleep_for(500ms);
  const auto start = std::chrono::steady_clock::now();
  world->close();
  check(std::chrono::steady_clock::now() - start < 2s, "Closing an exited World waited for a reply");
}

// Fake Godot: publishes an endpoint nobody listens on and exits when the project is
// "publish-and-exit"; otherwise logs and never publishes.
int fake_world(int argc, char** argv) {
  if (argc > 3 && std::filesystem::path(argv[3]).filename() == "publish-and-exit") {
    for (int i = 1; i + 1 < argc; ++i) {
      if (std::string_view(argv[i]) == "--endpoint-file") {
        std::ofstream(std::filesystem::u8path(argv[i + 1])) << "tcp://127.0.0.1:1";
      }
    }
    return 0;
  }
  std::cerr << "test startup log\n" << std::flush;
  std::this_thread::sleep_for(10s);
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string_view mode = argc > 1 ? argv[1] : "";
    if (mode == "--headless") {
      return fake_world(argc, argv);
    } else if (mode == "codec") {
      codec_test();
    } else if (mode == "startup") {
      startup_test(std::filesystem::absolute(argv[0]));
    } else if (mode == "close") {
      close_test(std::filesystem::absolute(argv[0]));
    } else {
      return 2;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
