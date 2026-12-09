#include "abi/handles.hpp"

#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {

void check(bool value, const char* message) {
  if (!value) throw std::runtime_error(std::string(message) + ": " + fsim_last_error());
}

void prior_error() {
  char* text = nullptr;
  check(fsim_config_merge("[]", "{}", &text) == FSIM_INVALID_ARGUMENT, "expected a prior error");
}

template <typename Call>
void plain_null(Call call) {
  prior_error();
  const std::string prior = fsim_last_error();
  check(call(), "plain accessor sentinel");
  check(prior != fsim_last_error() && std::strstr(fsim_last_error(), "NULL"), "plain accessor error");
}

void test_plain() {
  plain_null([] { return fsim_observation_seed(nullptr) == 0; });
  plain_null([] { return fsim_observation_step(nullptr) == 0; });
  plain_null([] { return fsim_observation_time(nullptr) == 0.0; });
  plain_null([] { return fsim_observation_robot_count(nullptr) == 0; });
  plain_null([] { return fsim_observation_event_count(nullptr) == 0; });
  plain_null([] { return fsim_observation_door_count(nullptr) == 0; });
  plain_null([] { return fsim_observation_obstacle_count(nullptr) == 0; });
  plain_null([] { return fsim_observation_pedestrian_id(nullptr, 0) == nullptr; });
  plain_null([] {
    const double placeholder = 1.;
    const double *poses = &placeholder, *vel = &placeholder, *legs = &placeholder;
    return fsim_observation_pedestrians(nullptr, &poses, &vel, &legs) == 0 && !poses && !vel && !legs;
  });

  fsim_observation obs;
  double placeholder = 1.0;
  const double* output = &placeholder;
  prior_error();
  const std::string prior = fsim_last_error();
  check(fsim_observation_pedestrians(&obs, &output, nullptr, nullptr) == 0 && !output, "empty output");
  check(fsim_observation_pedestrians(&obs, nullptr, nullptr, nullptr) == 0, "all outputs optional");
  check(prior == fsim_last_error(), "empty valid observation changed the error");
  obs.current.value.pedestrians.emplace().push_back({"ped", {1, 2, 3}, {4, 5}, {{{6, 7}, {8, 9}}}});
  obs.current.poses = {1, 2, 3};
  obs.current.velocities = {4, 5};
  obs.current.legs = {6, 7, 8, 9};
  check(fsim_observation_pedestrians(&obs, nullptr, nullptr, &output) == 1 && output[3] == 9,
    "selective pedestrian output");
  check(fsim_observation_pedestrians(&obs, nullptr, nullptr, nullptr) == 1, "count-only query");
  check(std::strcmp("ped", fsim_observation_pedestrian_id(&obs, 0)) == 0, "pedestrian ID");
  check(fsim_observation_pedestrian_id(&obs, 1) == nullptr && std::strstr(fsim_last_error(), "range"),
    "pedestrian ID bounds");
}

void test_structs_and_arguments() {
  fsim_world* world = nullptr;
  fsim_observation* output = nullptr;
  fsim_recorder* recorder = nullptr;
  char* text = nullptr;
  const double zero[3]{};
  check(fsim_world_launch(nullptr, nullptr) == FSIM_NULL_ARGUMENT, "launch output");
  check(fsim_world_connect(nullptr, 1, &world) == FSIM_NULL_ARGUMENT, "connect endpoint");
  check(fsim_world_configure(nullptr, "{}", 2) == FSIM_NULL_ARGUMENT, "configure World");
  check(fsim_world_close(nullptr) == FSIM_NULL_ARGUMENT, "close World");
  check(fsim_recorder_open(nullptr, nullptr, &recorder) == FSIM_NULL_ARGUMENT, "open directory");
  check(fsim_recorder_status(nullptr, nullptr) == FSIM_NULL_ARGUMENT, "recorder status");
  check(fsim_recorder_mark(nullptr, "label", nullptr, nullptr) == FSIM_NULL_ARGUMENT, "recorder mark");
  check(fsim_recorder_close(nullptr) == FSIM_NULL_ARGUMENT, "recorder close");
  check(fsim_world_reset(nullptr, 0, zero, 0, nullptr, &output) == FSIM_NULL_ARGUMENT, "reset World");
  check(fsim_world_step(nullptr, zero, 0, nullptr, 0, &output) == FSIM_NULL_ARGUMENT, "step World");

  struct ShortLaunch { uint32_t size; const char* godot; };
  const ShortLaunch short_launch{sizeof(ShortLaunch), nullptr};
  check(fsim_world_launch(reinterpret_cast<const fsim_launch_options*>(&short_launch),
    &world) == FSIM_INVALID_ARGUMENT && !world, "truncated launch options");
  struct LongLaunch { fsim_launch_options base; uint64_t extension; };
  LongLaunch extra{{sizeof(LongLaunch), "missing-godot-for-abi-case", nullptr, nullptr, 1, 1, 1}, 13};
  check(fsim_world_launch(&extra.base, &world) == FSIM_PROCESS && extra.extension == 13, "larger launch options");
  check(fsim_world_connect("tcp://127.0.0.1:1", 1, &world) == FSIM_OK, "connect without server traffic");
  const std::unique_ptr<fsim_world, decltype(&fsim_world_free)> guard(world, fsim_world_free);
  check(fsim_world_reset(world, 1, zero, 1, nullptr, &output) == FSIM_INVALID_ARGUMENT && !output,
    "wrong pose count");
  check(fsim_world_step(world, zero, 1, nullptr, 0, &output) == FSIM_INVALID_ARGUMENT && !output,
    "wrong action count");
  check(fsim_world_step(world, zero, 0, nullptr, 1, &output) == FSIM_NULL_ARGUMENT, "null command array");

  fsim_observation obs;
  obs.current.value.robots.push_back(fleetsim::core::RobotObservation{});
  obs.current.value.robots.front().id = "robot";
  struct ShortView { uint32_t size; };
  ShortView short_view{sizeof(ShortView)};
  check(fsim_observation_robot(&obs, 0, reinterpret_cast<fsim_robot_view*>(&short_view)) ==
    FSIM_INVALID_ARGUMENT && short_view.size == sizeof(ShortView), "truncated view");
  struct LongView { fsim_robot_view base; uint64_t extension; };
  LongView view{};
  view.base.struct_size = sizeof(LongView);
  view.extension = 42;
  check(fsim_observation_robot(&obs, 0, &view.base) == FSIM_OK &&
    view.base.struct_size == sizeof(LongView) && view.extension == 42 &&
    std::strcmp(view.base.id, "robot") == 0, "larger view overwrite");
  check(fsim_observation_robot(&obs, 1, &view.base) == FSIM_INVALID_ARGUMENT && view.extension == 42,
    "robot bounds");
  fsim_event_view event{};
  fsim_door_view door{};
  fsim_obstacle_view obstacle{};
  event.struct_size = sizeof(event);
  door.struct_size = sizeof(door);
  obstacle.struct_size = sizeof(obstacle);
  check(fsim_observation_event(&obs, 0, &event) == FSIM_INVALID_ARGUMENT, "event bounds");
  check(fsim_observation_door(&obs, 0, &door) == FSIM_INVALID_ARGUMENT, "door bounds");
  check(fsim_observation_obstacle(&obs, 0, &obstacle) == FSIM_INVALID_ARGUMENT, "obstacle bounds");
  check(fsim_observation_robot(nullptr, 0, &view.base) == FSIM_NULL_ARGUMENT, "null observation");
  const char* ids[] = {"r"};
  check(fsim_config_from_files(nullptr, "robot.json", nullptr, ids, 1, &text) == FSIM_NULL_ARGUMENT,
    "null map");
  check(fsim_config_from_files("missing-map-for-abi-case.json", "robot.json", nullptr, ids, 1, &text) ==
    FSIM_IO && !text, "missing map");
  check(fsim_config_merge("{}", "[1]", &text) == FSIM_INVALID_ARGUMENT && !text, "invalid patch");
  check(fsim_config_merge("{\"key\":{\"a\":1}}", "{\"key\":{\"b\":2}}", &text) == FSIM_OK &&
    std::strcmp(text, "{\"key\":{\"b\":2}}") == 0, "top-level replace");
  fsim_string_free(text);
  fsim_string_free(nullptr);
  fsim_world_free(nullptr);
  fsim_recorder_free(nullptr);
  fsim_observation_free(nullptr);
}

void test_errors() {
  constexpr const char* names[] = {"ok", "invalid_argument", "invalid_state", "step_mismatch",
    "unsupported", "internal", "protocol_version", "malformed", "io", "timeout", "process", "null_argument"};
  prior_error();
  const char* pointer = fsim_last_error();
  const std::string prior(pointer);
  std::string other;
  std::thread worker([&] {
    fsim_world_close(nullptr);
    other = fsim_last_error();
  });
  worker.join();
  check(!other.empty() && other != prior, "other thread error");
  for (int32_t i = FSIM_OK; i <= FSIM_NULL_ARGUMENT; ++i) {
    check(std::strcmp(fsim_status_name(i), names[i]) == 0, "status name");
  }
  check(std::strcmp(fsim_status_name(-1), "unknown") == 0 &&
    fsim_api_version() == FSIM_API_VERSION && fsim_protocol_version() == 5, "static accessors");
  check(fsim_last_error() == pointer && prior == pointer, "thread-local pointer or contents changed");
}
}  // namespace

int main() {
  try {
    test_plain();
    test_structs_and_arguments();
    test_errors();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
