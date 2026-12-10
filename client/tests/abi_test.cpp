#include "abi/handles.hpp"

#include <atomic>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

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
  plain_null([] { return fsim_map_id(nullptr) == nullptr; });
  plain_null([] { return fsim_map_version(nullptr) == 0; });
  plain_null([] { return fsim_map_annotation_count(nullptr, FSIM_ANNOTATION_ALL) == 0; });
  plain_null([] { return fsim_map_primitive_count(nullptr) == 0; });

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

void test_structs_and_arguments(const char* self) {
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
  LongLaunch extra{{sizeof(LongLaunch), "missing-godot-for-abi-case", nullptr, nullptr, 1, 1, 1, nullptr}, 13};
  check(fsim_world_launch(&extra.base, &world) == FSIM_PROCESS && extra.extension == 13, "larger launch options");
  // The first released layout, followed by an unwritable log path the library must not read. The test binary
  // stands in for Godot: it passes the executable check, then exits at once on the World arguments.
  struct LegacyLaunch {
    uint32_t size;
    const char* godot;
    const char* sim;
    const char* bind;
    uint32_t startup, request, stop;
  };
  struct TrappedLaunch { LegacyLaunch base; const char* trap; };
  static_assert(sizeof(LegacyLaunch) == offsetof(fsim_launch_options, log_path), "legacy launch layout");
  const TrappedLaunch legacy{{sizeof(LegacyLaunch), self, nullptr, nullptr, 10000, 1, 1},
    "missing-directory-for-abi-case/world.log"};
  check(fsim_world_launch(reinterpret_cast<const fsim_launch_options*>(&legacy.base), &world) == FSIM_PROCESS &&
    !world && std::strstr(fsim_last_error(), "exited before"), "legacy launch options");
  check(fsim_world_connect("tcp://127.0.0.1:1", 1, &world) == FSIM_OK, "connect without server traffic");
  const std::unique_ptr<fsim_world, decltype(&fsim_world_free)> guard(world, fsim_world_free);
  check(fsim_world_reset(world, 1, zero, 1, nullptr, &output) == FSIM_INVALID_ARGUMENT && !output,
    "wrong pose count");
  check(fsim_world_step(world, zero, 1, nullptr, 0, &output) == FSIM_INVALID_ARGUMENT && !output,
    "wrong action count");
  check(fsim_world_step(world, zero, 0, nullptr, 1, &output) == FSIM_NULL_ARGUMENT, "null command array");
  fsim_map* map = nullptr;
  check(fsim_world_map(nullptr, &map) == FSIM_NULL_ARGUMENT, "map of a NULL World");
  check(fsim_world_map(world, nullptr) == FSIM_NULL_ARGUMENT, "NULL World map output");
  check(fsim_world_map(world, &map) == FSIM_INVALID_STATE && !map && std::strstr(fsim_last_error(), "Configure"),
    "map before configure");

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

// Loads catalog YAML text through the ABI; on success the catalog JSON is left in `text`.
fsim_status load_catalog(const char* yaml, std::string& text) {
  const char* path = "abi_catalog_case.yaml";
  std::ofstream(path, std::ios::binary) << yaml;
  char* out = nullptr;
  const auto status = fsim_config_load_catalog(path, &out);
  std::remove(path);
  text = out ? out : "";
  fsim_string_free(out);
  return status;
}

void test_catalog() {
  char* out = nullptr;
  check(fsim_config_load_catalog(nullptr, &out) == FSIM_NULL_ARGUMENT, "null catalog path");
  check(fsim_config_load_catalog("catalog.yaml", nullptr) == FSIM_NULL_ARGUMENT, "null catalog output");
  check(fsim_config_load_catalog("missing-catalog-for-abi-case.yaml", &out) == FSIM_IO && !out, "missing catalog");
  std::string text;
  check(load_catalog("version: 1\nentries:\n"
    "- {id: rail, kind: static, lidar_transparent: false, parts: []}\n"
    "- {id: cart, kind: movable, lidar_transparent: no, parts: [{center: [0, 0.5], size: [1, 2]}]}\n", text) ==
    FSIM_OK && text == R"({"cart":{"parts":[{"center":[0,0.5],"size":[1,2]}],"lidar_transparent":false}})",
    "movable entries only");
  check(load_catalog("version: 1\nentries:\n"
    "- {id: a, kind: movable, lidar_transparent: false, parts: &shared [{center: [0, 0]}]}\n"
    "- {id: b, kind: movable, lidar_transparent: false, parts: *shared}\n", text) == FSIM_OK &&
    text == R"({"a":{"parts":[{"center":[0,0]}],"lidar_transparent":false},)"
            R"("b":{"parts":[{"center":[0,0]}],"lidar_transparent":false}})", "aliases");
  check(load_catalog("version: 1\nentries:\n- {id: a, kind: movable, lidar_transparent: false, parts: [{yaw: 1.0e-400, "
    "z_min: !!int 1:75, z_max: !!int 1:999999999999999999999999999999}]}\n", text) == FSIM_OK &&
    text == R"({"a":{"parts":[{"yaw":0.0,"z_min":135,"z_max":1e+30}],"lidar_transparent":false}})",
    "float underflow and sexagesimal integers as PyYAML reads them");
  check(load_catalog("version: 1\nentries:\n- {id: a, kind: movable, lidar_transparent: false, parts: ["
    "{signed: !!int \"1:+5\", spaced: !!int \"1: 5\", negative: !!int \"1:-5\", float: !!float \"1: 30.5\"}]}\n",
    text) == FSIM_OK &&
    text == R"({"a":{"parts":[{"signed":65,"spaced":65,"negative":55,"float":90.5}],"lidar_transparent":false}})",
    "sexagesimal components through Python's int() and float()");
  const std::string huge = "1" + std::string(400, '0');
  const std::pair<const char*, const char*> errors[] = {
    {"version: 2\nentries: []\n", "version"},
    {"entries: []\n", "version"},
    {"version: 1\nentries: {}\n", "list"},
    {"version: 1\nentries:\n- {kind: movable}\n", "string id"},
    {"version: 1\nentries:\n- {id: a, kind: fixed}\n", "static or movable"},
    {"version: 1\nentries:\n- {id: a, kind: movable, parts: []}\n", "lidar_transparent"},
    {"version: 1\nentries:\n- {id: a, kind: static}\n- {id: a, kind: static}\n", "Duplicate catalog id: a"},
    {"version: 1\nversion: 1\nentries: []\n", "Duplicate YAML key"},
    {"version: 1\nentries: [\n", "Invalid obstacle catalog YAML"},
    {"version: 1\nentries:\n- {id: a, kind: movable, lidar_transparent: false, parts: [{yaw: .inf}]}\n",
     "must be finite: entries[0].parts[0].yaw"},
    {"version: 1\nentries:\n- {id: a, kind: static, parts: [{z_max: -.inf}]}\n",
     "must be finite: entries[0].parts[0].z_max"},
    {"version: 1\nentries:\n- {id: a, kind: movable, lidar_transparent: false, parts: [{size: [.nan, 1]}]}\n",
     "must be finite: entries[0].parts[0].size[0]"},
    {"version: 1\nbase: &base {kind: static}\nentries:\n- {<<: *base, id: a}\n", "merge keys (<<)"},
    {"version: 1\nentries:\n- {id: a, kind: static, parts: [{yaw: 1.0e+309}]}\n",
     "must be finite: entries[0].parts[0].yaw"},
    {"version: 1\nentries:\n- {id: a, kind: static, parts: [{yaw: -1.0e+309}]}\n",
     "must be finite: entries[0].parts[0].yaw"},
    {"version: 1\nentries:\n- {id: a, kind: static, parts: [{yaw: !!int 01:30}]}\n", "Invalid YAML integer"},
  };
  for (const auto& [yaml, message] : errors) {
    check(load_catalog(yaml, text) == FSIM_INVALID_ARGUMENT && std::strstr(fsim_last_error(), message), message);
  }
  check(load_catalog(("version: 1\nentries:\n- {id: a, kind: static, parts: [{z_max: " + huge + "}]}\n").c_str(),
    text) == FSIM_INVALID_ARGUMENT && std::strstr(fsim_last_error(), "must be finite: entries[0].parts[0].z_max"),
    "integer beyond the double range");
  check(load_catalog(("version: 1\nentries:\n- {id: a, kind: static, parts: [{z_max: !!int 1:" + std::string(400, '9') +
    "}]}\n").c_str(), text) == FSIM_INVALID_ARGUMENT &&
    std::strstr(fsim_last_error(), "must be finite: entries[0].parts[0].z_max"),
    "sexagesimal integer beyond the double range");
}

// Every value of every view, with finders checked against the index, so that reads compare as strings.
std::string snapshot(const fsim_map* map) {
  std::string result;
  const auto add = [&](const void* data, size_t size) { result.append(static_cast<const char*>(data), size); };
  const auto text = [&](const char* value) { result.append(value ? value : "<NULL>").push_back('\0'); };
  fsim_annotation_view view{}, found{};
  view.struct_size = found.struct_size = sizeof(view);
  for (int32_t kind = FSIM_ANNOTATION_ALL; kind <= FSIM_ANNOTATION_OTHER; ++kind) {
    for (size_t i = 0; i < fsim_map_annotation_count(map, kind); ++i) {
      if (fsim_map_annotation(map, kind, i, &view) != FSIM_OK) return "annotation failed";
      if (fsim_map_find(map, view.id, &found) != FSIM_OK || found.json != view.json) return "find failed";
      text(view.id);
      add(&view.kind, sizeof(view.kind));
      text(view.label);
      text(view.room);
      add(view.center, sizeof(view.center));
      add(view.size, sizeof(view.size));
      add(&view.yaw, sizeof(view.yaw));
      add(&view.width, sizeof(view.width));
      add(&view.has_nav_point, sizeof(view.has_nav_point));
      add(view.nav_point, sizeof(view.nav_point));
      add(&view.has_motion, sizeof(view.has_motion));
      text(view.json);
    }
  }
  fsim_primitive_view box{}, found_box{};
  box.struct_size = found_box.struct_size = sizeof(box);
  for (size_t i = 0; i < fsim_map_primitive_count(map); ++i) {
    if (fsim_map_primitive(map, i, &box) != FSIM_OK) return "primitive failed";
    if (fsim_map_find_primitive(map, box.id, &found_box) != FSIM_OK || found_box.json != box.json) {
      return "find_primitive failed";
    }
    text(box.id);
    add(box.center, sizeof(box.center));
    add(box.size, sizeof(box.size));
    add(&box.yaw, sizeof(box.yaw));
    add(&box.z_min, sizeof(box.z_min));
    add(&box.z_max, sizeof(box.z_max));
    text(box.kind);
    add(&box.lidar_transparent, sizeof(box.lidar_transparent));
    text(box.json);
  }
  return result;
}

void test_maps(const char* path) {
  fsim_map* map = nullptr;
  check(fsim_map_load(nullptr, &map) == FSIM_NULL_ARGUMENT && !map, "NULL map path");
  check(fsim_map_load(path, nullptr) == FSIM_NULL_ARGUMENT, "NULL map output");
  check(fsim_map_load("missing-map-for-abi-case.json", &map) == FSIM_IO && !map, "missing map file");
  check(fsim_map_load(path, &map) == FSIM_OK && map, "load the map");
  const std::unique_ptr<fsim_map, decltype(&fsim_map_free)> guard(map, fsim_map_free);
  fsim_map_free(nullptr);

  prior_error();
  std::string prior = fsim_last_error();
  const size_t all = fsim_map_annotation_count(map, FSIM_ANNOTATION_ALL);
  const size_t zones = fsim_map_annotation_count(map, FSIM_ANNOTATION_ZONE);
  const size_t boxes = fsim_map_primitive_count(map);
  check(std::strcmp(fsim_map_id(map), "synthetic_ward") == 0 && fsim_map_version(map) == 2 && all > zones &&
    zones > 0 && boxes > 0 && prior == fsim_last_error(), "plain accessors with valid arguments");
  for (const int32_t kind : {-1, 5}) {
    prior_error();
    check(fsim_map_annotation_count(map, kind) == 0 && std::strstr(fsim_last_error(), "kind"), "unknown kind count");
  }

  fsim_annotation_view view{};
  view.struct_size = sizeof(view);
  fsim_primitive_view box{};
  box.struct_size = sizeof(box);
  check(fsim_map_annotation(nullptr, FSIM_ANNOTATION_ALL, 0, &view) == FSIM_NULL_ARGUMENT, "NULL map annotation");
  check(fsim_map_annotation(map, FSIM_ANNOTATION_ALL, 0, nullptr) == FSIM_NULL_ARGUMENT, "NULL annotation view");
  check(fsim_map_find(nullptr, "spawn", &view) == FSIM_NULL_ARGUMENT, "find in a NULL map");
  check(fsim_map_find(map, nullptr, &view) == FSIM_NULL_ARGUMENT, "find a NULL ID");
  check(fsim_map_find(map, "spawn", nullptr) == FSIM_NULL_ARGUMENT, "find without a view");
  check(fsim_map_primitive(nullptr, 0, &box) == FSIM_NULL_ARGUMENT, "NULL map primitive");
  check(fsim_map_primitive(map, 0, nullptr) == FSIM_NULL_ARGUMENT, "NULL primitive view");
  check(fsim_map_find_primitive(nullptr, "rail_part0", &box) == FSIM_NULL_ARGUMENT, "find_primitive in a NULL map");
  check(fsim_map_find_primitive(map, nullptr, &box) == FSIM_NULL_ARGUMENT, "find_primitive with a NULL ID");
  check(fsim_map_find_primitive(map, "rail_part0", nullptr) == FSIM_NULL_ARGUMENT, "find_primitive without a view");

  view.id = "untouched";
  check(fsim_map_annotation(map, 5, 0, &view) == FSIM_INVALID_ARGUMENT && std::strstr(fsim_last_error(), "kind"),
    "unknown kind view");
  check(fsim_map_annotation(map, -1, 0, &view) == FSIM_INVALID_ARGUMENT, "negative kind view");
  check(fsim_map_annotation(map, FSIM_ANNOTATION_ALL, all, &view) == FSIM_INVALID_ARGUMENT &&
    std::strstr(fsim_last_error(), "range"), "annotation bounds");
  check(fsim_map_annotation(map, FSIM_ANNOTATION_ZONE, zones, &view) == FSIM_INVALID_ARGUMENT, "zone bounds");
  check(fsim_map_annotation(map, FSIM_ANNOTATION_OTHER, 0, &view) == FSIM_INVALID_ARGUMENT, "no other kinds");
  check(fsim_map_find(map, "missing_id", &view) == FSIM_INVALID_ARGUMENT &&
    std::strstr(fsim_last_error(), "missing_id"), "unknown annotation ID");
  check(fsim_map_find(map, "rail_part0", &view) == FSIM_INVALID_ARGUMENT, "primitive ID as annotation ID");
  check(std::strcmp(view.id, "untouched") == 0, "rejected annotation calls wrote the view");
  box.id = "untouched";
  check(fsim_map_primitive(map, boxes, &box) == FSIM_INVALID_ARGUMENT && std::strstr(fsim_last_error(), "range"),
    "primitive bounds");
  check(fsim_map_find_primitive(map, "spawn", &box) == FSIM_INVALID_ARGUMENT &&
    std::strstr(fsim_last_error(), "spawn"), "annotation ID as primitive ID");
  check(std::strcmp(box.id, "untouched") == 0, "rejected primitive calls wrote the view");

  struct ShortView { uint32_t size; const char* id; };
  ShortView short_view{sizeof(ShortView), "untouched"};
  check(fsim_map_annotation(map, FSIM_ANNOTATION_ALL, 0, reinterpret_cast<fsim_annotation_view*>(&short_view)) ==
    FSIM_INVALID_ARGUMENT && std::strcmp(short_view.id, "untouched") == 0, "truncated annotation view");
  check(fsim_map_find_primitive(map, "rail_part0", reinterpret_cast<fsim_primitive_view*>(&short_view)) ==
    FSIM_INVALID_ARGUMENT && std::strcmp(short_view.id, "untouched") == 0, "truncated primitive view");
  struct LongAnnotation { fsim_annotation_view base; uint64_t extension; };
  LongAnnotation long_annotation{};
  long_annotation.base.struct_size = sizeof(LongAnnotation);
  long_annotation.extension = 42;
  check(fsim_map_find(map, "spawn", &long_annotation.base) == FSIM_OK &&
    long_annotation.base.struct_size == sizeof(LongAnnotation) && long_annotation.extension == 42 &&
    long_annotation.base.kind == FSIM_ANNOTATION_ZONE && !long_annotation.base.has_nav_point &&
    !long_annotation.base.room && long_annotation.base.label, "larger annotation view");
  struct LongPrimitive { fsim_primitive_view base; uint64_t extension; };
  LongPrimitive long_primitive{};
  long_primitive.base.struct_size = sizeof(LongPrimitive);
  long_primitive.extension = 42;
  check(fsim_map_find_primitive(map, "rail_part0", &long_primitive.base) == FSIM_OK &&
    long_primitive.base.struct_size == sizeof(LongPrimitive) && long_primitive.extension == 42 &&
    std::strcmp(long_primitive.base.kind, "static") == 0, "larger primitive view");

  prior_error();
  prior = fsim_last_error();
  check(fsim_map_find(map, "spawn", &view) == FSIM_OK && fsim_map_primitive(map, 0, &box) == FSIM_OK &&
    prior == fsim_last_error(), "successful views keep the error");

  const auto reference = snapshot(map);
  check(reference.size() > 1000 && reference.find("failed") == std::string::npos, "map snapshot");
  std::atomic<int> mismatches{0};
  const auto read = [&] {
    for (int i = 0; i < 200; ++i) {
      if (snapshot(map) != reference) ++mismatches;
    }
  };
  std::thread first(read), second(read);
  first.join();
  second.join();
  check(mismatches == 0, "concurrent reads of one map");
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

// Usage: fleetsim_abi_test SYNTHETIC_WARD_JSON
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  try {
    test_plain();
    test_structs_and_arguments(argv[0]);
    test_catalog();
    test_maps(argv[1]);
    test_errors();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
