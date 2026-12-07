#include "godot_obstacles.hpp"
#include "random_stream.hpp"
#include <cmath>
#include <limits>
#include <godot_cpp/core/class_db.hpp>

namespace cadence {
using namespace godot;
namespace {
constexpr double PI = 3.14159265358979323846;
constexpr double GOAL_CLEARANCE = 0.6;
constexpr double MIN_THRESHOLD_DEPTH = 0.04;
using Pose = std::array<double, 3>;

bool number(const Variant &value, double &out) {
  if (value.get_type() != Variant::INT && value.get_type() != Variant::FLOAT) return false;
  out = double(value);
  return std::isfinite(out);
}
bool pair(const Variant &value, double &x, double &y) {
  if (value.get_type() != Variant::ARRAY) return false;
  const Array array = value;
  return array.size() == 2 && number(array[0], x) && number(array[1], y);
}
bool pose_from(const Variant &value, Pose &pose) {
  if (value.get_type() != Variant::ARRAY) return false;
  const Array array = value;
  return array.size() == 3 && number(array[0], pose[0]) && number(array[1], pose[1]) && number(array[2], pose[2]);
}
bool has_only(const Dictionary &values, std::initializer_list<const char *> fields) {
  const Array keys = values.keys();
  for (int64_t i = 0; i < keys.size(); ++i) {
    if (std::none_of(fields.begin(), fields.end(), [&](const char *field) { return keys[i] == Variant(field); })) return false;
  }
  return true;
}
bool identifier(const Variant &value) {
  if (value.get_type() != Variant::STRING) return false;
  const String name = value;
  if (name.is_empty()) return false;
  for (int64_t i = 0; i < name.length(); ++i) {
    const auto c = name[i];
    if ((c < 'a' || c > 'z') && (c < 'A' || c > 'Z') && (!i || ((c < '0' || c > '9') && c != '_'))) return false;
  }
  return true;
}
bool rectangle(const Dictionary &data, Box &box, double &yaw) {
  if (!pair(data.get("center", {}), box.x, box.y) ||
      !pair(data.get("size", {}), box.half_x, box.half_y) || box.half_x <= 0 || box.half_y <= 0 ||
      !number(data.get("yaw", {}), yaw)) return false;
  box.half_x /= 2;
  box.half_y /= 2;
  box.cos_yaw = std::cos(yaw);
  box.sin_yaw = std::sin(yaw);
  return true;
}
bool part_from(const Dictionary &data, ObstaclePart &part) {
  return rectangle(data, part.box, part.yaw) && number(data.get("z_min", {}), part.lo)
    && number(data.get("z_max", {}), part.hi) && part.lo < part.hi;
}
Box transform(const Box &box, const Pose &pose, double c, double s) {
  return {pose[0] + c * box.x - s * box.y, pose[1] + s * box.x + c * box.y,
    box.half_x, box.half_y, c * box.cos_yaw - s * box.sin_yaw, s * box.cos_yaw + c * box.sin_yaw};
}
double extent(const Box &box, double x, double y) {
  return box.half_x * std::abs(x * box.cos_yaw + y * box.sin_yaw)
    + box.half_y * std::abs(y * box.cos_yaw - x * box.sin_yaw);
}
bool overlaps(const Box &a, const Box &b) {
  const auto separated = [&](double x, double y) {
    return std::abs((b.x - a.x) * x + (b.y - a.y) * y) > extent(a, x, y) + extent(b, x, y) + CONTACT_TOLERANCE;
  };
  return !separated(a.cos_yaw, a.sin_yaw) && !separated(-a.sin_yaw, a.cos_yaw)
    && !separated(b.cos_yaw, b.sin_yaw) && !separated(-b.sin_yaw, b.cos_yaw);
}
double distance(const Box &box, double x, double y) {
  const double dx = x - box.x, dy = y - box.y;
  return std::hypot(std::max(0.0, std::abs(dx * box.cos_yaw + dy * box.sin_yaw) - box.half_x),
    std::max(0.0, std::abs(dy * box.cos_yaw - dx * box.sin_yaw) - box.half_y));
}
struct Bounds {
  double left = INFINITY, right = -INFINITY, low = INFINITY, high = -INFINITY;
  void include(double x, double y, double ex = 0, double ey = 0) {
    left = std::min(left, x - ex);
    right = std::max(right, x + ex);
    low = std::min(low, y - ey);
    high = std::max(high, y + ey);
  }
  void include(const Box &box) { include(box.x, box.y, extent(box, 1, 0), extent(box, 0, 1)); }
  Box box(double pad = 0) const {
    return {left / 2 + right / 2, low / 2 + high / 2, (right - left) / 2 + pad, (high - low) / 2 + pad, 1, 0};
  }
};
Box swept_bounds(const Leaf &leaf) {
  Bounds bounds;
  if (leaf.turn == 0) {
    bounds.include(leaf.pose(0));
    bounds.include(leaf.pose(1));
    return bounds.box();
  }
  bounds.include(leaf.x, leaf.y);
  const double start = std::remainder(leaf.yaw, 2 * PI);
  const double end = start + leaf.turn;
  const auto tip = [&](double angle) {
    bounds.include(leaf.x + leaf.width * std::cos(angle), leaf.y + leaf.width * std::sin(angle));
  };
  tip(start);
  tip(end);
  for (int i = -5; i <= 5; ++i) {
    const double axis = i * PI / 2;
    if (axis >= std::min(start, end) && axis <= std::max(start, end)) tip(axis);
  }
  return bounds.box(leaf.thickness / 2);
}
bool query_position(const Box &box) {
  for (double coordinate : {box.x + extent(box, 1, 0), box.x - extent(box, 1, 0),
      box.y + extent(box, 0, 1), box.y - extent(box, 0, 1)}) {
    if (std::abs(coordinate) > std::numeric_limits<real_t>::max() || !std::isfinite(coordinate)) return false;
  }
  return true;
}
}

void CadenceObstacles::_bind_methods() {
  ClassDB::bind_method(D_METHOD("configure", "map", "robot", "doors", "options"), &CadenceObstacles::configure);
  ClassDB::bind_method(D_METHOD("is_empty"), &CadenceObstacles::is_empty);
  ClassDB::bind_method(D_METHOD("observe"), &CadenceObstacles::observe);
  ClassDB::bind_method(D_METHOD("lidar_shapes"), &CadenceObstacles::lidar_shapes);
  ClassDB::bind_method(D_METHOD("place", "seed", "robots", "explicit_poses"), &CadenceObstacles::place);
}
String CadenceObstacles::configure(const Dictionary &map, const Dictionary &robot,
    const Ref<CadenceDoors> &doors, const Dictionary &options) {
  if (!has_only(options, {"catalog", "placements", "observe"}) ||
      options.get("catalog", {}).get_type() != Variant::DICTIONARY ||
      options.get("placements", {}).get_type() != Variant::ARRAY ||
      options.get("observe", false).get_type() != Variant::BOOL) return "Invalid obstacles options";
  observe_ = options.get("observe", false);
  const Dictionary catalog = options["catalog"];
  Dictionary type_indices;
  const Array names = catalog.keys();
  for (int64_t i = 0; i < names.size(); ++i) {
    const Variant name = names[i];
    if (!identifier(name) || catalog[name].get_type() != Variant::DICTIONARY) return "Invalid obstacle catalog type";
    const Dictionary data = catalog[name];
    if (!has_only(data, {"parts", "lidar_transparent"}) ||
        data.get("parts", {}).get_type() != Variant::ARRAY ||
        data.get("lidar_transparent", {}).get_type() != Variant::BOOL) return "Invalid obstacle catalog entry";
    const Array parts = data["parts"];
    if (parts.is_empty()) return "Obstacle parts must be nonempty";
    Type type{String(name), {}, {}, bool(data["lidar_transparent"])};
    Bounds bounds;
    for (int64_t j = 0; j < parts.size(); ++j) {
      if (parts[j].get_type() != Variant::DICTIONARY) return "Invalid obstacle part";
      const Dictionary part_data = parts[j];
      ObstaclePart part;
      if (!has_only(part_data, {"center", "size", "yaw", "z_min", "z_max", "estimated"}) ||
          part_data.get("estimated", {}).get_type() != Variant::BOOL || !part_from(part_data, part))
        return "Invalid obstacle part";
      type.parts.push_back(part);
      bounds.include(part.box);
    }
    type.bounds = bounds.box();
    type_indices[name] = static_cast<int64_t>(types_.size());
    types_.push_back(std::move(type));
  }
  if (map.get("annotations", {}).get_type() != Variant::ARRAY) return "Invalid map annotations for obstacles";
  const Array annotations = map["annotations"];
  Dictionary zones;
  for (int64_t i = 0; i < annotations.size(); ++i) {
    if (annotations[i].get_type() != Variant::DICTIONARY) return "Invalid map annotation for obstacles";
    const Dictionary annotation = annotations[i];
    if (annotation.get("kind", "") == Variant("zone")) zones[annotation.get("id", "")] = annotation;
  }
  const Array placements = options["placements"];
  std::vector<int> next(types_.size(), 0);
  for (int64_t i = 0; i < placements.size(); ++i) {
    if (placements[i].get_type() != Variant::DICTIONARY) return "Invalid obstacle placement";
    const Dictionary data = placements[i];
    const Variant name = data.get("type", {}), count_value = data.get("count", {});
    if (!has_only(data, {"type", "count", "regions"}) || !type_indices.has(name)
        || count_value.get_type() != Variant::INT || data.get("regions", {}).get_type() != Variant::ARRAY)
      return "Invalid obstacle placement type, count or regions";
    const int64_t count = count_value;
    if (count < 0 || count > 1000 - int64_t(instances_.size())) return "Total obstacle count must be in [0, 1000]";
    const Array regions = data["regions"];
    if (regions.is_empty()) return "Obstacle regions must be nonempty";
    std::vector<Box> boxes;
    Dictionary seen;
    for (int64_t j = 0; j < regions.size(); ++j) {
      const Variant id = regions[j];
      Box box;
      double yaw;
      if (id.get_type() != Variant::STRING || !zones.has(id) || seen.has(id) || !rectangle(zones[id], box, yaw))
        return "Obstacle regions must be unique IDs of valid zones";
      seen[id] = true;
      boxes.push_back(box);
    }
    const size_t type = int64_t(type_indices[name]);
    for (int64_t j = 0; j < count; ++j) {
      const String id = types_[type].name + "_" + String::num_int64(next[type]++);
      instances_.push_back({id, type, boxes, fnv1a(id.utf8().get_data())});
    }
  }
  if (is_empty()) return "";
  if (robot.get("body", {}).get_type() != Variant::DICTIONARY ||
      robot.get("footprint", {}).get_type() != Variant::DICTIONARY) return "Invalid robot geometry for obstacle placement";
  const Dictionary body = robot["body"], footprint = robot["footprint"];
  if (footprint.get("center", {}).get_type() != Variant::DICTIONARY) return "Invalid robot footprint center";
  const Dictionary center = footprint["center"];
  if (!number(body.get("z_min", {}), body_lo_) || !number(body.get("z_max", {}), body_hi_) || body_lo_ >= body_hi_ ||
      !number(footprint.get("radius", {}), disc_.radius) || disc_.radius <= 0 ||
      !number(center.get("x", {}), disc_.center_x) || !number(center.get("y", {}), disc_.center_y))
    return "Invalid robot geometry for obstacle placement";
  if (map.get("primitives", {}).get_type() != Variant::ARRAY) return "Invalid map geometry for obstacle placement";
  const Array primitives = map["primitives"];
  std::vector<Box> boxes;
  for (int64_t i = 0; i < primitives.size(); ++i) {
    ObstaclePart part;
    if (primitives[i].get_type() != Variant::DICTIONARY || !part_from(primitives[i], part) ||
        !query_position(part.box)) return "Invalid map geometry for obstacles";
    fixed_.push_back(part);
    boxes.push_back(part.box);
  }
  fixed_geometry_ = StaticGeometry(std::move(boxes));
  for (int64_t i = 0; i < annotations.size(); ++i) {
    const Dictionary annotation = annotations[i];
    const Variant kind = annotation.get("kind", "");
    std::array<double, 2> goal;
    if ((kind == Variant("point") || kind == Variant("door")) &&
        pair(annotation.get("nav_point", {}), goal[0], goal[1])) goals_.push_back(goal);
    if (kind != Variant("door")) continue;
    double x, y, width, yaw;
    if (!pair(annotation.get("center", {}), x, y) || !number(annotation.get("width", {}), width) || width <= 0 ||
        !number(annotation.get("yaw", {}), yaw)) return "Invalid door threshold for obstacle placement";
    Box threshold{x, y, width / 2, MIN_THRESHOLD_DEPTH / 2, std::cos(yaw), std::sin(yaw)};
    // Compiled openings have no depth. Recover it from aligned jambs where available.
    for (double side : {-1.0, 1.0}) {
      const double px = x + side * threshold.half_x * threshold.cos_yaw;
      const double py = y + side * threshold.half_x * threshold.sin_yaw;
      std::vector<size_t> jambs;
      fixed_geometry_.candidates(px, py, CONTACT_TOLERANCE, jambs);
      for (size_t j : jambs) {
        const Box &wall = fixed_[j].box;
        const double lateral = (wall.y-y)*threshold.cos_yaw - (wall.x-x)*threshold.sin_yaw;
        if (std::abs(lateral) <= CONTACT_TOLERANCE && distance(wall, px, py) <= CONTACT_TOLERANCE)
          threshold.half_y = std::max(threshold.half_y, extent(wall, -threshold.sin_yaw, threshold.cos_yaw));
      }
    }
    door_space_.push_back(threshold);
  }
  for (const Door &door : doors->doors) {
    door_space_.push_back(door.threshold);
    for (const Leaf &leaf : door.leaves) door_space_.push_back(swept_bounds(leaf));
  }
  return "";
}
Array CadenceObstacles::lidar_shapes() const {
  Array result;
  for (const auto &instance : instances_) {
    Array parts;
    for (const auto &part : types_[instance.type].parts) {
      parts.push_back(Array::make(part.box.x, part.box.y, 2 * part.box.half_x, 2 * part.box.half_y,
        part.yaw, part.lo, part.hi));
    }
    result.push_back(Array::make(instance.id, parts));
  }
  return result;
}
Dictionary CadenceObstacles::place(int64_t seed, const PackedFloat64Array &robots,
    const Dictionary &explicit_poses) const {
  Array keys = explicit_poses.keys();
  for (int64_t i = 0; i < keys.size(); ++i) {
    if (keys[i].get_type() != Variant::STRING ||
        std::none_of(instances_.begin(), instances_.end(), [&](const Instance &o) { return Variant(o.id) == keys[i]; })) {
      Dictionary error;
      error["error"] = "Unknown obstacle ID";
      return error;
    }
  }
  std::vector<Box> bounds;
  std::vector<Pose> poses(instances_.size());
  const auto valid = [&](const Type &type, const Pose &pose) {
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    const Box bound = transform(type.bounds, pose, c, s);
    if (!query_position(bound)) return false;
    for (const Box &box : bounds) if (overlaps(bound, box)) return false;
    for (const Box &box : door_space_) if (overlaps(bound, box)) return false;
    for (const auto &goal : goals_)
      if (distance(bound, goal[0], goal[1]) <= GOAL_CLEARANCE + CONTACT_TOLERANCE) return false;
    std::vector<size_t> candidates;
    for (const auto &part : type.parts) {
      const Box box = transform(part.box, pose, c, s);
      fixed_geometry_.candidates(box.x, box.y, std::hypot(box.half_x, box.half_y) + CONTACT_TOLERANCE, candidates);
      for (size_t at : candidates) {
        const auto &wall = fixed_[at];
        if (part.lo <= wall.hi && part.hi >= wall.lo && overlaps(box, wall.box)) return false;
      }
      if (part.lo > body_hi_ || part.hi < body_lo_) continue;
      for (int64_t i = 0; i < robots.size(); i += 3) {
        const double rc = std::cos(robots[i+2]), rs = std::sin(robots[i+2]);
        const double x = robots[i] + rc * disc_.center_x - rs * disc_.center_y;
        const double y = robots[i+1] + rs * disc_.center_x + rc * disc_.center_y;
        if (distance(box, x, y) <= disc_.radius + CONTACT_TOLERANCE) return false;
      }
    }
    bounds.push_back(bound);
    return true;
  };
  for (bool explicit_pass : {true, false}) {
    for (size_t i = 0; i < instances_.size(); ++i) {
      const auto &instance = instances_[i];
      if (explicit_poses.has(instance.id) != explicit_pass) continue;
      const auto &type = types_[instance.type];
      Pose &pose = poses[i];
      bool placed = false;
      if (explicit_pass) {
        placed = pose_from(explicit_poses[instance.id], pose) && valid(type, pose);
      } else {
        const uint64_t key = splitmix64(uint64_t(seed) ^ instance.key);
        uint64_t counter = 0;
        for (int attempt = 0; attempt < 4096 && !placed; ++attempt) {
          const auto &zone = instance.regions[size_t(stream_uniform(key, counter) * instance.regions.size())];
          const double x = (2 * stream_uniform(key, counter) - 1) * zone.half_x;
          const double y = (2 * stream_uniform(key, counter) - 1) * zone.half_y;
          pose = {zone.x + zone.cos_yaw*x - zone.sin_yaw*y, zone.y + zone.sin_yaw*x + zone.cos_yaw*y,
            (2 * stream_uniform(key, counter) - 1) * PI};
          placed = valid(type, pose);
        }
      }
      if (!placed) {
        Dictionary error;
        error["error"] = String(explicit_pass ? "Invalid explicit obstacle pose: " : "Could not place obstacle: ") + instance.id;
        return error;
      }
    }
  }
  Dictionary layout;
  for (size_t i = 0; i < instances_.size(); ++i) {
    Dictionary data;
    data["type"] = types_[instances_[i].type].name;
    data["pose"] = Array::make(poses[i][0], poses[i][1], poses[i][2]);
    layout[instances_[i].id] = data;
  }
  Dictionary result;
  result["layout"] = layout;
  return result;
}
std::vector<PlacedObstacle> CadenceObstacles::geometry(const Dictionary &layout) const {
  std::vector<PlacedObstacle> result;
  for (const auto &instance : instances_) {
    const Dictionary data = layout[instance.id];
    Pose pose;
    if (!pose_from(data["pose"], pose)) continue;
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    auto &obstacle = result.emplace_back(PlacedObstacle{instance.id, {}});
    for (const auto &part : types_[instance.type].parts)
      obstacle.parts.push_back({transform(part.box, pose, c, s), part.yaw + pose[2], part.lo, part.hi});
  }
  return result;
}
}
