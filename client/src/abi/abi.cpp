#include "handles.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <exception>
#include <limits>
#include <utility>

namespace {
namespace core = fleetsim::core;
using core::Json;
using core::Result;

thread_local std::string error_text;
thread_local bool error_fallback = false;

fsim_status fail(fsim_status status, std::string_view message) noexcept {
  try {
    error_text.assign(message);
    error_fallback = false;
  } catch (...) {
    error_fallback = true;
  }
  return status;
}

fsim_status finish(const Result& result) noexcept {
  if (result) return FSIM_OK;
  return fail(static_cast<fsim_status>(result.status), result.message);
}

template <typename Call>
fsim_status guarded(Call call) noexcept {
  try {
    return call();
  } catch (const std::exception& error) {
    return fail(FSIM_INTERNAL, error.what());
  } catch (...) {
    return fail(FSIM_INTERNAL, "Unexpected internal error");
  }
}

fsim_status missing(const char* text) noexcept { return fail(FSIM_NULL_ARGUMENT, text); }
fsim_status invalid(const char* text) noexcept { return fail(FSIM_INVALID_ARGUMENT, text); }
fsim_status disconnected() noexcept { return fail(FSIM_IO, "The transport is closed"); }

uint32_t struct_size(const void* value) noexcept {
  uint32_t size;
  std::memcpy(&size, value, sizeof(size));
  return size;
}

// minimum is the first released size; trailing fields added later are read only when covered.
template <typename T>
bool size_ok(const T* value, size_t minimum = sizeof(T)) noexcept {
  return struct_size(value) >= minimum;
}

bool json_object(std::string_view text, Json& json) {
  json = Json::parse(text, nullptr, false);
  return json.is_object();
}

fsim_status give_text(const Json& json, char** out) {
  const auto text = json.dump();
  auto result = std::make_unique<char[]>(text.size() + 1);
  std::memcpy(result.get(), text.c_str(), text.size() + 1);
  *out = result.release();
  return FSIM_OK;
}

std::chrono::milliseconds timeout(uint32_t value, uint32_t fallback = 60000) {
  return std::chrono::milliseconds(value ? value : fallback);
}

// A C string cannot carry a NUL, so such a field is absent rather than cut short.
std::optional<std::string> event_text(const Json& event, const char* key) {
  const auto value = event.find(key);
  if (value == event.end() || !value->is_string()) return std::nullopt;
  const auto& text = value->get_ref<const std::string&>();
  if (text.find('\0') != std::string::npos) return std::nullopt;
  return text;
}

// Runs after the World has advanced, so an event of a kind this version does not know must not fail here.
void build_views(ObservationSlot& slot) {
  const auto& value = slot.value;
  slot.events.resize(value.events.size());
  for (size_t i = 0; i < value.events.size(); ++i) {
    auto& copy = slot.events[i];
    // Fields come from the same text as json, so invalid UTF-8 reads as U+FFFD in both.
    copy.json = value.events[i].dump(-1, ' ', false, Json::error_handler_t::replace);
    const auto event = Json::parse(copy.json);
    copy.type = event_text(event, "type");
    copy.robot = event_text(event, "robot");
    copy.with = event_text(event, "with");
    copy.other = event_text(event, "other");
    const auto time = event.find("time");
    copy.time = time != event.end() && time->is_number() ? time->get<double>() :
      std::numeric_limits<double>::quiet_NaN();
  }
  const size_t count = value.pedestrians ? value.pedestrians->size() : 0;
  slot.poses.resize(count * 3);
  slot.velocities.resize(count * 2);
  slot.legs.resize(count * 4);
  for (size_t i = 0; i < count; ++i) {
    const auto& pedestrian = (*value.pedestrians)[i];
    std::copy(pedestrian.pose.begin(), pedestrian.pose.end(), slot.poses.begin() + i * 3);
    std::copy(pedestrian.velocity.begin(), pedestrian.velocity.end(), slot.velocities.begin() + i * 2);
    std::copy(pedestrian.legs[0].begin(), pedestrian.legs[0].end(), slot.legs.begin() + i * 4);
    std::copy(pedestrian.legs[1].begin(), pedestrian.legs[1].end(), slot.legs.begin() + i * 4 + 2);
  }
}

template <typename Call>
fsim_status observe(fsim_observation** out, Call call) {
  std::unique_ptr<fsim_observation> fresh;
  if (!*out) fresh = std::make_unique<fsim_observation>();
  auto& handle = fresh ? *fresh : **out;
  const auto result = call(handle.pending.value);
  if (!result) return finish(result);
  build_views(handle.pending);
  std::swap(handle.pending, handle.current);
  if (fresh) *out = fresh.release();
  return FSIM_OK;
}

fsim_scan scan_view(const core::Scan& scan) noexcept {
  return {scan.angle_min, scan.angle_max, scan.angle_increment, scan.range_min, scan.range_max,
    scan.ranges.empty() ? nullptr : scan.ranges.data(), scan.ranges.size()};
}

template <typename Return, typename Read>
Return plain(const fsim_observation* obs, Read read) noexcept {
  if (!obs) {
    missing("Observation is NULL");
    return Return{};
  }
  return read(obs->current);
}

template <typename View, typename Read>
fsim_status view_at(const fsim_observation* obs, size_t index, View* out, Read read) noexcept {
  return guarded([&]() -> fsim_status {
    if (!obs || !out) return missing("Observation or view is NULL");
    if (!size_ok(out)) return invalid("Observation view struct_size is too small");
    View view{};
    view.struct_size = out->struct_size;
    if (!read(obs->current, index, view)) return invalid("Observation index is out of range");
    *out = view;
    return FSIM_OK;
  });
}

bool known_kind(int32_t kind) noexcept {
  return kind >= FSIM_ANNOTATION_ALL && kind <= FSIM_ANNOTATION_OTHER;
}

template <typename Return, typename Read>
Return plain_map(const fsim_map* map, Read read) noexcept {
  if (!map) {
    missing("Map is NULL");
    return Return{};
  }
  return read(*map->value);
}

void fill(const core::Annotation& item, fsim_annotation_view& view) noexcept {
  view.id = item.id.c_str();
  view.kind = static_cast<int32_t>(item.kind);
  view.label = item.label ? item.label->c_str() : nullptr;
  view.room = item.room ? item.room->c_str() : nullptr;
  std::copy(item.center.begin(), item.center.end(), view.center);
  std::copy(item.size.begin(), item.size.end(), view.size);
  view.yaw = item.yaw;
  view.width = item.width;
  view.has_nav_point = item.has_nav_point;
  std::copy(item.nav_point.begin(), item.nav_point.end(), view.nav_point);
  view.has_motion = item.has_motion;
  view.json = item.json.c_str();
}

void fill(const core::Primitive& item, fsim_primitive_view& view) noexcept {
  view.id = item.id.c_str();
  std::copy(item.center.begin(), item.center.end(), view.center);
  std::copy(item.size.begin(), item.size.end(), view.size);
  view.yaw = item.yaw;
  view.z_min = item.z_min;
  view.z_max = item.z_max;
  view.kind = item.kind ? item.kind->c_str() : nullptr;
  view.lidar_transparent = item.lidar_transparent;
  view.json = item.json.c_str();
}

// `select` runs after the handle and view checks. It returns the item, or NULL after it sets the
// error text of an FSIM_INVALID_ARGUMENT failure.
template <typename View, typename Select>
fsim_status map_view(const fsim_map* map, View* out, Select select) noexcept {
  return guarded([&]() -> fsim_status {
    if (!map || !out) return missing("Map or view is NULL");
    if (!size_ok(out)) return invalid("Map view struct_size is too small");
    const auto* item = select(*map->value);
    if (!item) return FSIM_INVALID_ARGUMENT;
    View view{};
    view.struct_size = out->struct_size;
    fill(*item, view);
    *out = view;
    return FSIM_OK;
  });
}

static_assert(static_cast<int>(core::AnnotationKind::point) == FSIM_ANNOTATION_POINT &&
  static_cast<int>(core::AnnotationKind::door) == FSIM_ANNOTATION_DOOR &&
  static_cast<int>(core::AnnotationKind::zone) == FSIM_ANNOTATION_ZONE &&
  static_cast<int>(core::AnnotationKind::other) == FSIM_ANNOTATION_OTHER);
static_assert(static_cast<int>(core::Status::ok) == FSIM_OK &&
  static_cast<int>(core::Status::invalid_argument) == FSIM_INVALID_ARGUMENT &&
  static_cast<int>(core::Status::invalid_state) == FSIM_INVALID_STATE &&
  static_cast<int>(core::Status::step_mismatch) == FSIM_STEP_MISMATCH &&
  static_cast<int>(core::Status::unsupported) == FSIM_UNSUPPORTED &&
  static_cast<int>(core::Status::internal) == FSIM_INTERNAL &&
  static_cast<int>(core::Status::protocol_version) == FSIM_PROTOCOL_VERSION &&
  static_cast<int>(core::Status::malformed) == FSIM_MALFORMED &&
  static_cast<int>(core::Status::io) == FSIM_IO &&
  static_cast<int>(core::Status::timeout) == FSIM_TIMEOUT &&
  static_cast<int>(core::Status::process) == FSIM_PROCESS &&
  static_cast<int>(core::Status::null_argument) == FSIM_NULL_ARGUMENT);
}  // namespace

extern "C" {
uint32_t fsim_api_version(void) { return FSIM_API_VERSION; }
uint32_t fsim_protocol_version(void) { return 5; }

const char* fsim_status_name(fsim_status status) {
  if (status < FSIM_OK || status > FSIM_NULL_ARGUMENT) return "unknown";
  return core::status_name(static_cast<core::Status>(status)).data();
}

const char* fsim_last_error(void) {
  return error_fallback ? "Failed to store the error message" : error_text.c_str();
}

fsim_status fsim_world_launch(const fsim_launch_options* options, fsim_world** out) {
  return guarded([&]() -> fsim_status {
    if (!out) return missing("World output is NULL");
    constexpr size_t log_offset = offsetof(fsim_launch_options, log_path);
    if (options && !size_ok(options, log_offset)) return invalid("Launch options struct_size is too small");
    core::LaunchOptions config;
    if (options) {
      if (options->godot_path) config.godot = std::filesystem::u8path(options->godot_path);
      if (options->sim_path) config.sim = std::filesystem::u8path(options->sim_path);
      if (options->bind) config.bind = options->bind;
      config.startup_timeout = timeout(options->startup_timeout_ms);
      config.request_timeout = timeout(options->request_timeout_ms);
      config.stop_timeout = timeout(options->stop_timeout_ms, 10000);
      if (struct_size(options) >= log_offset + sizeof(options->log_path) && options->log_path) {
        config.log = std::filesystem::u8path(options->log_path);
      }
    }
    auto handle = std::make_unique<fsim_world>();
    if (auto result = core::World::launch(config, handle->value); !result) return finish(result);
    *out = handle.release();
    return FSIM_OK;
  });
}

fsim_status fsim_world_connect(const char* endpoint, uint32_t request_timeout_ms, fsim_world** out) {
  return guarded([&]() -> fsim_status {
    if (!endpoint || !out) return missing("Endpoint or World output is NULL");
    auto handle = std::make_unique<fsim_world>();
    if (auto result = core::World::connect(endpoint, timeout(request_timeout_ms), handle->value); !result) {
      return finish(result);
    }
    *out = handle.release();
    return FSIM_OK;
  });
}

fsim_status fsim_world_close(fsim_world* world) {
  return guarded([&] {
    return world ? finish(world->value->close()) : missing("World is NULL");
  });
}

void fsim_world_free(fsim_world* world) { delete world; }

fsim_status fsim_world_configure(fsim_world* world, const char* text, size_t length) {
  return guarded([&]() -> fsim_status {
    if (!world || !text) return missing("World or configuration is NULL");
    if (!world->value->connected()) return disconnected();
    Json config;
    if (!json_object({text, length}, config)) return invalid("Configuration must be a JSON object");
    return finish(world->value->configure(config));
  });
}

fsim_status fsim_config_from_files(const char* map, const char* spec, const char* noise,
                                   const char* const* ids, size_t count, char** out) {
  return guarded([&]() -> fsim_status {
    if (!map || !spec || !ids || !out) return missing("Map path, robot spec, robot IDs or output is NULL");
    for (size_t i = 0; i < count; ++i) {
      if (!ids[i]) return missing("Robot ID is NULL");
    }
    Json config;
    const auto result = core::config_from_files(std::filesystem::u8path(map), std::filesystem::u8path(spec),
      noise ? std::filesystem::u8path(noise) : std::filesystem::path{}, config);
    if (!result) return finish(result);
    auto& robots = config["robots"] = Json::array();
    for (size_t i = 0; i < count; ++i) robots.push_back(ids[i]);
    return give_text(config, out);
  });
}

fsim_status fsim_config_merge(const char* config, const char* patch, char** out) {
  return guarded([&]() -> fsim_status {
    if (!config || !patch || !out) return missing("Configuration, patch or output is NULL");
    Json result, edits;
    if (!json_object(config, result) || !json_object(patch, edits)) {
      return invalid("Configuration and patch must be JSON objects");
    }
    for (auto it = edits.begin(); it != edits.end(); ++it) result[it.key()] = std::move(it.value());
    return give_text(result, out);
  });
}

fsim_status fsim_config_load_catalog(const char* path, char** out) {
  return guarded([&]() -> fsim_status {
    if (!path || !out) return missing("Catalog path or output is NULL");
    Json catalog;
    if (const auto result = core::load_catalog(std::filesystem::u8path(path), catalog); !result) {
      return finish(result);
    }
    return give_text(catalog, out);
  });
}

void fsim_string_free(char* text) { delete[] text; }

fsim_status fsim_world_reset(fsim_world* world, uint64_t seed, const double* poses, size_t count,
                             const fsim_reset_options* options, fsim_observation** out) {
  return guarded([&]() -> fsim_status {
    if (!world || !poses || !out) return missing("World, poses or observation output is NULL");
    if (options && !size_ok(options)) return invalid("Reset options struct_size is too small");
    if (!world->value->connected()) return disconnected();
    if (count != world->value->robot_count()) return invalid("Expected three pose values per configured robot");
    core::ResetOptions reset;
    if (options && options->doors_json && !json_object(options->doors_json, reset.doors.emplace())) {
      return invalid("Initial doors must be a JSON object");
    }
    if (options && options->obstacles_json &&
        !json_object(options->obstacles_json, reset.obstacles.emplace())) {
      return invalid("Initial obstacles must be a JSON object");
    }
    world->inputs.assign(poses, poses + count * 3);
    return observe(out, [&](auto& pending) { return world->value->reset(seed, world->inputs, reset, pending); });
  });
}

fsim_status fsim_world_step(fsim_world* world, const double* actions, size_t count,
                            const fsim_command* commands, size_t command_count, fsim_observation** out) {
  return guarded([&]() -> fsim_status {
    if (!world || !actions || !out || (command_count != 0 && !commands)) {
      return missing("World, actions, commands or observation output is NULL");
    }
    if (!world->value->connected()) return disconnected();
    auto cursor = reinterpret_cast<const unsigned char*>(commands);
    world->commands.clear();
    for (size_t i = 0; i < command_count; ++i) {
      uint32_t size;
      std::memcpy(&size, cursor, sizeof(size));
      if (size < sizeof(fsim_command)) return invalid("Command struct_size is too small");
      fsim_command item;
      std::memcpy(&item, cursor, sizeof(item));
      if (!item.target_id) return missing("Command target ID is NULL");
      if (item.target_kind != FSIM_TARGET_DOOR ||
          (item.command != FSIM_DOOR_OPEN && item.command != FSIM_DOOR_CLOSE) ||
          item.params_json) {
        return invalid("Expected a door open or close command without parameters");
      }
      const auto command = item.command == FSIM_DOOR_OPEN ? core::DoorCommand::open : core::DoorCommand::close;
      world->commands.push_back({core::TargetKind::door, item.target_id, command, std::nullopt});
      if (i + 1 < command_count) cursor += size;
    }
    if (count != world->value->robot_count()) return invalid("Expected two action values per configured robot");
    world->inputs.assign(actions, actions + count * 2);
    return observe(out, [&](auto& pending) {
      return world->value->step(world->inputs, world->commands, pending);
    });
  });
}

uint64_t fsim_observation_seed(const fsim_observation* obs) {
  return plain<uint64_t>(obs, [](const auto& slot) { return slot.value.seed; });
}
uint64_t fsim_observation_step(const fsim_observation* obs) {
  return plain<uint64_t>(obs, [](const auto& slot) { return slot.value.step; });
}
double fsim_observation_time(const fsim_observation* obs) {
  return plain<double>(obs, [](const auto& slot) { return slot.value.time; });
}
size_t fsim_observation_robot_count(const fsim_observation* obs) {
  return plain<size_t>(obs, [](const auto& slot) { return slot.value.robots.size(); });
}
size_t fsim_observation_event_count(const fsim_observation* obs) {
  return plain<size_t>(obs, [](const auto& slot) { return slot.events.size(); });
}
size_t fsim_observation_door_count(const fsim_observation* obs) {
  return plain<size_t>(obs, [](const auto& slot) { return slot.value.doors.size(); });
}
size_t fsim_observation_obstacle_count(const fsim_observation* obs) {
  return plain<size_t>(obs, [](const auto& slot) {
    return slot.value.obstacles ? slot.value.obstacles->size() : 0;
  });
}

fsim_status fsim_observation_robot(const fsim_observation* obs, size_t index, fsim_robot_view* out) {
  return view_at(obs, index, out, [](const auto& slot, size_t i, auto& view) {
    if (i >= slot.value.robots.size()) return false;
    const auto& robot = slot.value.robots[i];
    view.id = robot.id.c_str();
    view.active = robot.active;
    view.terminated_this_step = robot.terminated_this_step;
    std::copy(robot.pose.begin(), robot.pose.end(), view.pose);
    std::copy(robot.velocity.begin(), robot.velocity.end(), view.velocity);
    view.scan = scan_view(robot.scan);
    view.has_sensed = robot.has_sensed;
    if (robot.has_sensed) {
      view.sensed_scan = scan_view(robot.sensed_scan);
      std::copy(robot.sensed_pose.begin(), robot.sensed_pose.end(), view.sensed_pose);
      std::copy(robot.sensed_velocity.begin(), robot.sensed_velocity.end(), view.sensed_velocity);
    }
    return true;
  });
}

fsim_status fsim_observation_event(const fsim_observation* obs, size_t index, fsim_event_view* out) {
  return view_at(obs, index, out, [](const auto& slot, size_t i, auto& view) {
    if (i >= slot.events.size()) return false;
    const auto& event = slot.events[i];
    const auto text = [](const std::optional<std::string>& value) { return value ? value->c_str() : nullptr; };
    view.type = text(event.type);
    view.robot = text(event.robot);
    view.with = text(event.with);
    view.other = text(event.other);
    view.time = event.time;
    view.json = event.json.c_str();
    return true;
  });
}

fsim_status fsim_observation_door(const fsim_observation* obs, size_t index, fsim_door_view* out) {
  return view_at(obs, index, out, [](const auto& slot, size_t i, auto& view) {
    constexpr int32_t states[] = {FSIM_DOOR_CLOSED, FSIM_DOOR_OPENING, FSIM_DOOR_OPEN, FSIM_DOOR_CLOSING};
    if (i >= slot.value.doors.size()) return false;
    const auto& door = slot.value.doors[i];
    view.id = door.id.c_str();
    view.state = states[static_cast<size_t>(door.state)];
    view.fraction = door.fraction;
    view.blocked = door.blocked;
    return true;
  });
}

fsim_status fsim_observation_obstacle(const fsim_observation* obs, size_t index, fsim_obstacle_view* out) {
  return view_at(obs, index, out, [](const auto& slot, size_t i, auto& view) {
    if (!slot.value.obstacles || i >= slot.value.obstacles->size()) return false;
    const auto& obstacle = (*slot.value.obstacles)[i];
    view.id = obstacle.id.c_str();
    view.type = obstacle.type.c_str();
    std::copy(obstacle.pose.begin(), obstacle.pose.end(), view.pose);
    return true;
  });
}

size_t fsim_observation_pedestrians(const fsim_observation* obs, const double** poses,
                                    const double** velocities, const double** legs) {
  const size_t count = plain<size_t>(obs, [](const auto& slot) {
    return slot.value.pedestrians ? slot.value.pedestrians->size() : 0;
  });
  if (poses) *poses = count ? obs->current.poses.data() : nullptr;
  if (velocities) *velocities = count ? obs->current.velocities.data() : nullptr;
  if (legs) *legs = count ? obs->current.legs.data() : nullptr;
  return count;
}

const char* fsim_observation_pedestrian_id(const fsim_observation* obs, size_t index) {
  return plain<const char*>(obs, [&](const auto& slot) -> const char* {
    if (!slot.value.pedestrians || index >= slot.value.pedestrians->size()) {
      invalid("Pedestrian index is out of range");
      return nullptr;
    }
    return (*slot.value.pedestrians)[index].id.c_str();
  });
}

void fsim_observation_free(fsim_observation* obs) { delete obs; }

fsim_status fsim_map_load(const char* path, fsim_map** out) {
  return guarded([&]() -> fsim_status {
    if (!path || !out) return missing("Map path or output is NULL");
    auto handle = std::make_unique<fsim_map>();
    if (auto result = core::Map::load(std::filesystem::u8path(path), handle->value); !result) return finish(result);
    *out = handle.release();
    return FSIM_OK;
  });
}

fsim_status fsim_world_map(const fsim_world* world, fsim_map** out) {
  return guarded([&]() -> fsim_status {
    if (!world || !out) return missing("World or map output is NULL");
    auto handle = std::make_unique<fsim_map>();
    if (auto result = world->value->map(handle->value); !result) return finish(result);
    *out = handle.release();
    return FSIM_OK;
  });
}

void fsim_map_free(fsim_map* map) { delete map; }

const char* fsim_map_id(const fsim_map* map) {
  return plain_map<const char*>(map, [](const core::Map& value) { return value.id().c_str(); });
}

uint32_t fsim_map_version(const fsim_map* map) {
  return plain_map<uint32_t>(map, [](const core::Map& value) { return value.version(); });
}

size_t fsim_map_annotation_count(const fsim_map* map, int32_t kind) {
  return plain_map<size_t>(map, [&](const core::Map& value) -> size_t {
    if (!known_kind(kind)) {
      invalid("Unknown annotation kind");
      return 0;
    }
    return kind == FSIM_ANNOTATION_ALL ? value.annotations().size() :
      value.indices(static_cast<core::AnnotationKind>(kind)).size();
  });
}

fsim_status fsim_map_annotation(const fsim_map* map, int32_t kind, size_t index, fsim_annotation_view* out) {
  return map_view(map, out, [&](const core::Map& value) -> const core::Annotation* {
    if (!known_kind(kind)) {
      invalid("Unknown annotation kind");
      return nullptr;
    }
    const auto& all = value.annotations();
    if (kind == FSIM_ANNOTATION_ALL && index < all.size()) return &all[index];
    if (kind != FSIM_ANNOTATION_ALL) {
      const auto& indices = value.indices(static_cast<core::AnnotationKind>(kind));
      if (index < indices.size()) return &all[indices[index]];
    }
    invalid("Annotation index is out of range");
    return nullptr;
  });
}

fsim_status fsim_map_find(const fsim_map* map, const char* id, fsim_annotation_view* out) {
  if (!id) return missing("Annotation ID is NULL");
  return map_view(map, out, [&](const core::Map& value) {
    const auto* item = value.find(id);
    if (!item) fail(FSIM_INVALID_ARGUMENT, std::string("Unknown annotation ID: ") + id);
    return item;
  });
}

size_t fsim_map_primitive_count(const fsim_map* map) {
  return plain_map<size_t>(map, [](const core::Map& value) { return value.primitives().size(); });
}

fsim_status fsim_map_primitive(const fsim_map* map, size_t index, fsim_primitive_view* out) {
  return map_view(map, out, [&](const core::Map& value) -> const core::Primitive* {
    if (index < value.primitives().size()) return &value.primitives()[index];
    invalid("Primitive index is out of range");
    return nullptr;
  });
}

fsim_status fsim_map_find_primitive(const fsim_map* map, const char* id, fsim_primitive_view* out) {
  if (!id) return missing("Primitive ID is NULL");
  return map_view(map, out, [&](const core::Map& value) {
    const auto* item = value.find_primitive(id);
    if (!item) fail(FSIM_INVALID_ARGUMENT, std::string("Unknown primitive ID: ") + id);
    return item;
  });
}

fsim_status fsim_recorder_open(const char* directory, const fsim_recorder_options* options,
                               fsim_recorder** out) {
  return guarded([&]() -> fsim_status {
    if (!directory || !out) return missing("Recording directory or output is NULL");
    if (options && !size_ok(options)) return invalid("Recorder options struct_size is too small");
    core::RecorderOptions config;
    if (options) {
      if (options->keep != FSIM_KEEP_ALL && options->keep != FSIM_KEEP_INCIDENTS) {
        return invalid("Expected all or incidents for recorder keep");
      }
      config.keep = options->keep == FSIM_KEEP_ALL ? core::RecordingKeep::all : core::RecordingKeep::incidents;
      config.include_scans = options->include_scans != 0;
    }
    auto handle = std::make_unique<fsim_recorder>();
    if (auto result = core::EpisodeRecorder::open(std::filesystem::u8path(directory), config, handle->value);
        !result) return finish(result);
    *out = handle.release();
    return FSIM_OK;
  });
}

fsim_status fsim_world_attach_recorder(fsim_world* world, fsim_recorder* recorder) {
  return guarded([&] {
    return world && recorder ? finish(world->value->attach_recorder(recorder->value)) :
      missing("World or recorder is NULL");
  });
}

fsim_status fsim_recorder_mark(fsim_recorder* recorder, const char* label,
                               const char* robot_id, const char* data) {
  return guarded([&]() -> fsim_status {
    if (!recorder || !label) return missing("Recorder or label is NULL");
    const auto& status = recorder->value->status();
    if (!status) return finish(status);
    Json payload = Json::object();
    if (data && !json_object(data, payload)) return invalid("Mark data must be a JSON object");
    std::optional<std::string> robot;
    if (robot_id) robot.emplace(robot_id);
    return finish(recorder->value->mark(label, robot, payload));
  });
}

fsim_status fsim_recorder_status(const fsim_recorder* recorder, const char** message_out) {
  return guarded([&] {
    if (!recorder) return missing("Recorder is NULL");
    const auto& status = recorder->value->status();
    if (message_out) *message_out = status.message.c_str();
    return finish(status);
  });
}

fsim_status fsim_recorder_close(fsim_recorder* recorder) {
  return guarded([&] { return recorder ? finish(recorder->value->close()) : missing("Recorder is NULL"); });
}

void fsim_recorder_free(fsim_recorder* recorder) { delete recorder; }
}  // extern "C"
