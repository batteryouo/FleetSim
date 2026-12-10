#include <fleetsim/core.hpp>

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace fleetsim::core {
namespace {

// Each message names the item, such as "annotations[3] (north1_door)", and the field.
[[noreturn]] void malformed(std::string_view item, const std::string& problem) {
  throw std::invalid_argument(std::string(item) + ": " + problem);
}

std::string item_name(const char* list, size_t index) {
  return std::string(list) + "[" + std::to_string(index) + "]";
}

const Json& field(const Json& item, const char* key, std::string_view where) {
  const auto found = item.find(key);
  if (found == item.end()) malformed(where, std::string(key) + " is missing");
  return *found;
}

const std::string& string_field(const Json& item, const char* key, std::string_view where) {
  const auto& value = field(item, key, where);
  if (!value.is_string()) malformed(where, std::string(key) + " must be a string");
  return value.get_ref<const std::string&>();
}

// Views return these strings as C strings, which end at the first NUL.
const std::string& c_string(const Json& item, const char* key, std::string_view where) {
  const auto& value = string_field(item, key, where);
  if (value.find('\0') != std::string::npos) malformed(where, std::string(key) + " must not contain NUL characters");
  return value;
}

bool finite(const Json& value) {
  return value.is_number() && std::isfinite(value.get<double>());
}

double number(const Json& item, const char* key, std::string_view where) {
  const auto& value = field(item, key, where);
  if (!finite(value)) malformed(where, std::string(key) + " must be a finite number");
  return value.get<double>();
}

std::array<double, 2> pair(const Json& item, const char* key, std::string_view where) {
  const auto& value = field(item, key, where);
  if (!value.is_array() || value.size() != 2 || !finite(value[0]) || !finite(value[1])) {
    malformed(where, std::string(key) + " must be two finite numbers");
  }
  return {value[0].get<double>(), value[1].get<double>()};
}

Annotation annotation(const Json& item, std::string where) {
  if (!item.is_object()) malformed(where, "must be a JSON object");
  Annotation result;
  result.id = c_string(item, "id", where);
  where += " (" + result.id + ")";
  const auto& kind = string_field(item, "kind", where);
  if (kind == "point") {
    result.kind = AnnotationKind::point;
    result.label = c_string(item, "label", where);
    result.center = pair(item, "point", where);
    result.has_nav_point = true;
    result.nav_point = pair(item, "nav_point", where);
  } else if (kind == "door") {
    result.kind = AnnotationKind::door;
    // A door that belongs to no room, such as a corridor door, has a null room.
    if (const auto& room = field(item, "room", where); !room.is_null()) {
      if (!room.is_string()) malformed(where, "room must be a string or null");
      result.room = c_string(item, "room", where);
    }
    result.center = pair(item, "center", where);
    result.width = number(item, "width", where);
    result.yaw = number(item, "yaw", where);
    result.has_nav_point = true;
    result.nav_point = pair(item, "nav_point", where);
    if (const auto motion = item.find("motion"); motion != item.end()) {
      if (!motion->is_object()) malformed(where, "motion must be a JSON object");
      result.has_motion = true;
    }
  } else if (kind == "zone") {
    result.kind = AnnotationKind::zone;
    result.label = c_string(item, "label", where);
    result.center = pair(item, "center", where);
    result.size = pair(item, "size", where);
    result.yaw = number(item, "yaw", where);
  }
  result.json = item.dump();
  return result;
}

Primitive primitive(const Json& item, std::string where) {
  if (!item.is_object()) malformed(where, "must be a JSON object");
  Primitive result;
  result.id = c_string(item, "id", where);
  where += " (" + result.id + ")";
  result.center = pair(item, "center", where);
  result.size = pair(item, "size", where);
  result.yaw = number(item, "yaw", where);
  result.z_min = number(item, "z_min", where);
  result.z_max = number(item, "z_max", where);
  if (item.contains("kind")) result.kind = c_string(item, "kind", where);
  if (const auto flag = item.find("lidar_transparent"); flag != item.end()) {
    if (!flag->is_boolean()) malformed(where, "lidar_transparent must be a boolean");
    result.lidar_transparent = flag->get<bool>();
  }
  result.json = item.dump();
  return result;
}

}  // namespace

Result Map::load(const std::filesystem::path& path, std::shared_ptr<const Map>& out) {
  std::ifstream file(path, std::ios::binary);
  if (!file) return {Status::io, "Cannot read " + path.u8string()};
  Json data;
  try {
    data = Json::parse(file);
  } catch (const Json::exception& error) {
    return {Status::invalid_argument, "Cannot parse map " + path.u8string() + ": " + error.what()};
  }
  return build(data, out);
}

Result Map::build(const Json& data, std::shared_ptr<const Map>& out) {
  try {
    std::shared_ptr<Map> map(new Map());
    if (!data.is_object()) malformed("map", "must be a JSON object");
    const auto& version = field(data, "version", "map");
    if (!version.is_number_integer() || (version != 1 && version != 2)) malformed("map", "version must be 1 or 2");
    if (field(data, "frame", "map") != "rep103") malformed("map", "frame must be \"rep103\"");
    map->version_ = version.get<uint32_t>();
    map->id_ = c_string(data, "id", "map");
    const auto& primitives = field(data, "primitives", "map");
    if (!primitives.is_array()) malformed("map", "primitives must be an array");
    const auto& annotations = field(data, "annotations", "map");
    if (!annotations.is_array()) malformed("map", "annotations must be an array");
    for (size_t i = 0; i < primitives.size(); ++i) {
      auto item = primitive(primitives[i], item_name("primitives", i));
      if (!map->primitive_ids_.emplace(item.id, i).second) {
        malformed(item_name("primitives", i) + " (" + item.id + ")", "id is not unique");
      }
      map->primitives_.push_back(std::move(item));
    }
    for (size_t i = 0; i < annotations.size(); ++i) {
      auto item = annotation(annotations[i], item_name("annotations", i));
      if (!map->annotation_ids_.emplace(item.id, i).second) {
        malformed(item_name("annotations", i) + " (" + item.id + ")", "id is not unique");
      }
      map->kinds_[static_cast<size_t>(item.kind) - 1].push_back(i);
      map->annotations_.push_back(std::move(item));
    }
    out = std::move(map);
    return {};
  } catch (const std::invalid_argument& error) {
    return {Status::invalid_argument, error.what()};
  } catch (const Json::exception& error) {
    return {Status::invalid_argument, error.what()};
  }
}

const std::vector<size_t>& Map::indices(AnnotationKind kind) const noexcept {
  return kinds_[static_cast<size_t>(kind) - 1];
}

const Annotation* Map::find(std::string_view id) const noexcept {
  const auto found = annotation_ids_.find(id);
  return found == annotation_ids_.end() ? nullptr : &annotations_[found->second];
}

const Primitive* Map::find_primitive(std::string_view id) const noexcept {
  const auto found = primitive_ids_.find(id);
  return found == primitive_ids_.end() ? nullptr : &primitives_[found->second];
}

}  // namespace fleetsim::core
