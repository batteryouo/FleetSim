#include "godot_pedestrians.hpp"
#include <cmath>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/array.hpp>

namespace cadence {
using namespace godot;
namespace {
bool number(const Variant &value, double &out) {
  if (value.get_type() != Variant::FLOAT && value.get_type() != Variant::INT) {
    return false;
  }
  out = static_cast<double>(value);
  return std::isfinite(out);
}
bool pair(const Variant &value, double &x, double &y) {
  if (value.get_type() != Variant::ARRAY) {
    return false;
  }
  const Array array = value;
  return array.size() == 2 && number(array[0], x) && number(array[1], y);
}
bool finite(const PackedFloat64Array &values) {
  for (int64_t i = 0; i < values.size(); ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}
String identifier(std::size_t index) { return "pedestrian_" + String::num_uint64(index); }
}
std::vector<Box> CadencePedestrians::episode_boxes(const CadenceDoors &doors) const {
  auto boxes = doors.obstacles();
  if (obstacle_boxes_) boxes.insert(boxes.end(), obstacle_boxes_->begin(), obstacle_boxes_->end());
  return boxes;
}
void CadencePedestrians::set_obstacles(const Ref<CadenceObstacles> &obstacles, const Dictionary &layout) {
  auto boxes = std::make_shared<std::vector<Box>>();
  for (const auto &obstacle : obstacles->geometry(layout))
    for (const auto &part : obstacle.parts)
      if (part.lo <= 1.8 && part.hi >= 0) boxes->push_back(part.box);
  obstacle_boxes_ = std::move(boxes);
}
void CadencePedestrians::reset_doors(const Ref<CadenceDoors> &doors) {
  if (configured_ && doors.is_valid()) {
    std::vector<bool> passable;
    for (const Door &door : doors->doors) passable.push_back(door.fraction == 1);
    simulation_.set_doors(episode_boxes(*doors.ptr()),true,false,passable);
  }
}
bool CadencePedestrians::advance_doors(const Ref<CadenceDoors> &doors, const PackedFloat64Array &robots,
    const PackedByteArray &active, double dt) {
  bool opened = false;
  if (!configured_ || doors.is_null() || robots.size()!=3*active.size() || !std::isfinite(dt) || dt<=0
      || !doors->advance(robots,active,disc_,simulation_,dt,opened)) return false;
  std::vector<bool> passable;
  for (const Door &door : doors->doors) passable.push_back(door.fraction == 1);
  simulation_.set_doors(episode_boxes(*doors.ptr()),false,opened,passable);
  return true;
}
void CadencePedestrians::_bind_methods() {
  ClassDB::bind_method(D_METHOD("reset_doors","doors"), &CadencePedestrians::reset_doors);
  ClassDB::bind_method(D_METHOD("set_obstacles", "obstacles", "layout"), &CadencePedestrians::set_obstacles);
  ClassDB::bind_method(D_METHOD("advance_doors","doors","robots","active","dt"), &CadencePedestrians::advance_doors);
  ClassDB::bind_method(D_METHOD("configure", "map", "robot", "options"), &CadencePedestrians::configure);
  ClassDB::bind_method(D_METHOD("fork"), &CadencePedestrians::fork);
  ClassDB::bind_method(D_METHOD("reset", "seed", "robots"), &CadencePedestrians::reset);
  ClassDB::bind_method(D_METHOD("advance", "robots", "active", "dt"), &CadencePedestrians::advance);
  ClassDB::bind_method(D_METHOD("legs"), &CadencePedestrians::legs);
  ClassDB::bind_method(D_METHOD("observation"), &CadencePedestrians::observation);
  ClassDB::bind_method(D_METHOD("error"), &CadencePedestrians::error);
}
int CadencePedestrians::configure(const Dictionary &map, const Dictionary &robot, const Dictionary &options) {
  const auto profile = OS::get_singleton()->get_environment("CADENCE_ROUTE_PROFILE").utf8();
  routing_profile(profile.get_data());
  configured_ = false;
  obstacle_boxes_.reset();
  const auto invalid = [&](const String &message) { error_ = message; return ERR_INVALID_PARAMETER; };
  const Array keys = options.keys();
  for (int64_t i = 0; i < keys.size(); ++i) {
    const Variant key = keys[i];
    if (key != Variant("count") && key != Variant("goals") && key != Variant("spawn_regions")
        && key != Variant("avoid_robots") && key != Variant("observe")) {
      return invalid("Unknown pedestrian option");
    }
  }
  if (options.get("count", Variant()).get_type() != Variant::INT
      || static_cast<int64_t>(options["count"]) < 0 || static_cast<int64_t>(options["count"]) > 10000) {
    return invalid("pedestrians.count must be an integer in [0, 10000]");
  }
  for (const char *key : {"avoid_robots", "observe"}) {
    if (options.has(key) && options[key].get_type() != Variant::BOOL) {
      return invalid("Pedestrian flags must be booleans");
    }
  }
  PedestrianConfig config;
  config.count = static_cast<std::size_t>(static_cast<int64_t>(options["count"]));
  config.avoid_robots = options.get("avoid_robots", false);
  if (robot.get("footprint", Variant()).get_type() != Variant::DICTIONARY) {
    return invalid("Pedestrians require a circular robot footprint");
  }
  const Dictionary footprint = robot["footprint"];
  if (footprint.get("type", "") != Variant("circle")
      || footprint.get("center", Variant()).get_type() != Variant::DICTIONARY) {
    return invalid("Pedestrians require a circular robot footprint with a centre map");
  }
  const Dictionary center = footprint["center"];
  if (!number(footprint.get("radius", Variant()), disc_.radius) || disc_.radius <= 0
      || !number(center.get("x", Variant()), disc_.center_x) || !number(center.get("y", Variant()), disc_.center_y)) {
    return invalid("Invalid robot footprint");
  }
  if (map.get("primitives", Variant()).get_type() != Variant::ARRAY
      || map.get("annotations", Variant()).get_type() != Variant::ARRAY) {
    return invalid("Pedestrians require compiled primitives and annotations");
  }
  const Array primitives = map["primitives"], annotations = map["annotations"];
  for (int64_t i = 0; i < primitives.size(); ++i) {
    if (primitives[i].get_type() != Variant::DICTIONARY) {
      return invalid("Pedestrian map primitives must be maps");
    }
    const Dictionary primitive = primitives[i];
    double x = 0, y = 0, width = 0, depth = 0, yaw = 0, lo = 0, hi = 0;
    if (!pair(primitive.get("center", Variant()), x, y) || !pair(primitive.get("size", Variant()), width, depth)
        || !number(primitive.get("yaw", Variant()), yaw) || !number(primitive.get("z_min", Variant()), lo)
        || !number(primitive.get("z_max", Variant()), hi) || width <= 0 || depth <= 0 || hi <= lo) {
      return invalid("Invalid pedestrian map geometry");
    }
    if (lo <= 1.8 && hi >= 0) {
      config.boxes.push_back({x, y, width / 2, depth / 2, std::cos(yaw), std::sin(yaw)});
    }
  }
  Dictionary by_id;
  for (int64_t i = 0; i < annotations.size(); ++i) {
    if (annotations[i].get_type() != Variant::DICTIONARY) {
      return invalid("Invalid map annotation");
    }
    const Dictionary annotation = annotations[i];
    if (annotation.get("id", Variant()).get_type() != Variant::STRING || by_id.has(annotation["id"])) {
      return invalid("Map annotation ids must be unique strings");
    }
    by_id[annotation["id"]] = annotation;
  }
  Array goal_ids;
  if (options.has("goals")) {
    if (options["goals"].get_type() != Variant::ARRAY || static_cast<Array>(options["goals"]).is_empty()) {
      return invalid("pedestrians.goals must be a nonempty array of point/door annotation ids");
    }
    goal_ids = options["goals"];
  } else {
    for (int64_t i = 0; i < annotations.size(); ++i) {
      const Dictionary annotation = annotations[i];
      if (annotation.get("kind", "") == Variant("point")) {
        goal_ids.push_back(annotation["id"]);
      }
    }
  }
  Dictionary seen;
  for (int64_t i = 0; i < goal_ids.size(); ++i) {
    if (goal_ids[i].get_type() != Variant::STRING || !by_id.has(goal_ids[i]) || seen.has(goal_ids[i])) {
      return invalid("Pedestrian goals must be unique existing annotation ids");
    }
    seen[goal_ids[i]] = true;
    const Dictionary annotation = by_id[goal_ids[i]];
    Point point;
    if ((annotation.get("kind", "") != Variant("point") && annotation.get("kind", "") != Variant("door"))
        || !pair(annotation.get("nav_point", Variant()), point.x, point.y)) {
      return invalid("Pedestrian goals must refer to point/door nav_points");
    }
    config.goals.push_back(point);
  }
  if (options.has("spawn_regions")) {
    if (options["spawn_regions"].get_type() != Variant::ARRAY) {
      return invalid("pedestrians.spawn_regions must be an array of zone ids");
    }
    const Array zones = options["spawn_regions"];
    seen.clear();
    for (int64_t i = 0; i < zones.size(); ++i) {
      if (zones[i].get_type() != Variant::STRING || !by_id.has(zones[i]) || seen.has(zones[i])) {
        return invalid("Pedestrian spawn regions must be unique existing zone ids");
      }
      seen[zones[i]] = true;
      const Dictionary annotation = by_id[zones[i]];
      SpawnZone zone;
      if (annotation.get("kind", "") != Variant("zone")
          || !pair(annotation.get("center", Variant()), zone.center.x, zone.center.y)
          || !pair(annotation.get("size", Variant()), zone.width, zone.depth) || zone.width <= 0 || zone.depth <= 0
          || !number(annotation.get("yaw", Variant()), zone.yaw)) {
        return invalid("Pedestrian spawn regions must refer to rectangular zones");
      }
      config.zones.push_back(zone);
    }
  }
  std::string problem;
  if (!simulation_.configure(config, problem)) {
    return invalid(String(problem.c_str()));
  }
  error_ = "";
  configured_ = true;
  return OK;
}
Ref<CadencePedestrians> CadencePedestrians::fork() const {
  Ref<CadencePedestrians> candidate;
  candidate.instantiate();
  candidate->simulation_ = simulation_;
  candidate->obstacle_boxes_ = obstacle_boxes_;
  candidate->disc_ = disc_;
  candidate->configured_ = configured_;
  return candidate;
}
bool CadencePedestrians::reset(int64_t seed, const PackedFloat64Array &robots) {
  if (!configured_ || seed < 0 || robots.size() % 3 != 0 || !finite(robots)) {
    error_ = "Pedestrian reset requires finite robot poses and a nonnegative seed";
    return false;
  }
  std::string problem;
  const bool ok = simulation_.reset(static_cast<std::uint64_t>(seed), robots.ptr(), robots.size() / 3, disc_, problem);
  error_ = String(problem.c_str());
  return ok;
}
PackedFloat64Array CadencePedestrians::advance(const PackedFloat64Array &robots, const PackedByteArray &active, double dt) {
  PackedFloat64Array buffer;
  if (!configured_ || robots.size() != active.size() * 3 || !finite(robots) || !std::isfinite(dt) || dt <= 0) {
    error_ = "Pedestrian advance requires finite matching robot buffers and positive dt";
    return buffer;
  }
  for (const LegMotion &leg : simulation_.advance(robots.ptr(), active.ptr(), active.size(), disc_, dt)) {
    for (double value : {leg.x0, leg.y0, leg.yaw0, leg.phase0, leg.amplitude0,
        leg.x1, leg.y1, leg.yaw1, leg.phase1, leg.amplitude1, static_cast<double>(leg.side), static_cast<double>(leg.pedestrian)}) {
      buffer.push_back(value);
    }
  }
  return buffer;
}
PackedFloat64Array CadencePedestrians::legs() const {
  PackedFloat64Array output;
  for (const LegMotion &leg : simulation_.legs()) {
    const Point point = leg_position(leg, 0, 0);
    output.push_back(point.x); output.push_back(point.y);
  }
  return output;
}
Dictionary CadencePedestrians::observation() const {
  Dictionary output;
  for (std::size_t i = 0; i < simulation_.agents.size(); ++i) {
    const Pedestrian &p = simulation_.agents[i];
    Dictionary data;
    data["pose"] = Array::make(p.position.x, p.position.y, p.yaw);
    data["velocity"] = Array::make(p.velocity.x, p.velocity.y);
    Array legs;
    for (int side : {-1, 1}) {
      const LegMotion leg{p.position.x, p.position.y, p.yaw, p.phase, p.amplitude,
        p.position.x, p.position.y, p.yaw, p.phase, p.amplitude, side, i};
      const Point point = leg_position(leg, 0, 0);
      legs.push_back(Array::make(point.x, point.y));
    }
    data["legs"] = legs;
    output[identifier(i)] = data;
  }
  return output;
}
}
