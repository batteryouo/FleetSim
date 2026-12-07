#include "godot_collision.hpp"
#include "pedestrians.hpp"
#include <cmath>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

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
bool field(const Dictionary &value, const char *key, double &out) {
  return number(value.get(key, Variant()), out);
}
bool pair(const Variant &value, double &x, double &y) {
  if (value.get_type() != Variant::ARRAY) {
    return false;
  }
  const Array array = value;
  return array.size() == 2 && number(array[0], x) && number(array[1], y);
}
bool finite(const PackedFloat64Array &values) {
  for (int64_t index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index])) {
      return false;
    }
  }
  return true;
}
}

void CadenceCollision::_bind_methods() {
  ClassDB::bind_method(D_METHOD("set_doors", "doors"), &CadenceCollision::set_doors);
  ClassDB::bind_method(D_METHOD("set_episode", "doors", "obstacles", "layout"), &CadenceCollision::set_episode);
  ClassDB::bind_method(D_METHOD("configure", "map", "robot"), &CadenceCollision::configure);
  ClassDB::bind_method(D_METHOD("contacts", "states"), &CadenceCollision::contacts);
  ClassDB::bind_method(D_METHOD("sweep", "states", "end_states", "velocities", "active", "dt", "legs"),
    &CadenceCollision::sweep, DEFVAL(PackedFloat64Array()));
}
int CadenceCollision::configure(const Dictionary &map, const Dictionary &robot) {
  configured_ = false;
  auto invalid = []() {
    UtilityFunctions::push_error("Collision requires a valid compiled REP-103 map and robot spec");
    return ERR_INVALID_PARAMETER;
  };
  if (map.get("frame", "") != Variant("rep103") || map.get("primitives", Variant()).get_type() != Variant::ARRAY
      || robot.get("body", Variant()).get_type() != Variant::DICTIONARY
      || robot.get("footprint", Variant()).get_type() != Variant::DICTIONARY) {
    return invalid();
  }
  const Dictionary body = robot["body"], footprint = robot["footprint"];
  if (footprint.get("type", "") != Variant("circle") || footprint.get("center", Variant()).get_type() != Variant::DICTIONARY) {
    return invalid();
  }
  const Dictionary center = footprint["center"];
  Disc disc;
  double body_lo, body_hi;
  if (!field(body, "z_min", body_lo) || !field(body, "z_max", body_hi) || body_hi <= body_lo
      || !field(footprint, "radius", disc.radius) || disc.radius <= 0
      || !field(center, "x", disc.center_x) || !field(center, "y", disc.center_y)) {
    return invalid();
  }
  std::vector<Box> boxes;
  PackedStringArray ids;
  const Array primitives = map["primitives"];
  for (int64_t index = 0; index < primitives.size(); ++index) {
    if (primitives[index].get_type() != Variant::DICTIONARY) {
      return invalid();
    }
    const Dictionary primitive = primitives[index];
    double x, y, width, depth, yaw, lo, hi;
    if (primitive.get("id", Variant()).get_type() != Variant::STRING
        || !pair(primitive.get("center", Variant()), x, y)
        || !pair(primitive.get("size", Variant()), width, depth) || width <= 0 || depth <= 0
        || !field(primitive, "yaw", yaw) || !field(primitive, "z_min", lo)
        || !field(primitive, "z_max", hi) || hi <= lo) {
      return invalid();
    }
    // Closed intervals: geometry touching the body's height range blocks it, as in map validation.
    if (lo <= body_hi && hi >= body_lo) {
      boxes.push_back({x, y, width / 2, depth / 2, std::cos(yaw), std::sin(yaw)});
      ids.push_back(primitive["id"]);
    }
  }
  geometry_ = StaticGeometry(std::move(boxes));
  disc_ = disc;
  body_lo_ = body_lo;
  body_hi_ = body_hi;
  door_ids_.clear();
  obstacle_ids_.clear();
  obstacle_boxes_.clear();
  hits_legs_ = body_lo <= LEG_HEIGHT && body_hi >= 0;
  ids_ = ids;
  configured_ = true;
  return OK;
}
void CadenceCollision::set_doors(const Ref<CadenceDoors> &doors) {
  if (doors.is_null() || !configured_) return;
  door_ids_.clear();
  std::vector<Box> boxes;
  for (size_t i = 0; i < doors->doors.size(); ++i) {
    const auto &door = doors->doors[i];
    for (const auto &leaf : door.leaves) {
      if (body_hi_ < 0 || body_lo_ > leaf.height) continue;
      boxes.push_back(leaf.pose(door.fraction));
      door_ids_.push_back(doors->ids[i]);
    }
  }
  boxes.insert(boxes.end(), obstacle_boxes_.begin(), obstacle_boxes_.end());
  combined_ = StaticGeometry(std::move(boxes));
  combined_.overlay(geometry_);
}
void CadenceCollision::set_episode(const Ref<CadenceDoors> &doors, const Ref<CadenceObstacles> &obstacles,
    const Dictionary &layout) {
  obstacle_boxes_.clear();
  obstacle_ids_.clear();
  if (obstacles.is_valid() && !layout.is_empty()) {
    for (const auto &obstacle : obstacles->geometry(layout)) {
      for (const auto &part : obstacle.parts) {
        if (part.lo > body_hi_ || part.hi < body_lo_) continue;
        obstacle_boxes_.push_back(part.box);
        obstacle_ids_.push_back(obstacle.id);
      }
    }
  }
  set_doors(doors);
}
Array CadenceCollision::contacts_to_array(const std::vector<Contact> &contacts) const {
  Array result;
  for (const Contact &contact : contacts) {
    Dictionary item;
    item["robot"] = static_cast<int64_t>(contact.robot);
    const int64_t index = static_cast<int64_t>(contact.other);
    if (contact.with_pedestrian) {
      item["with"] = "pedestrian";
      item["other"] = "pedestrian_" + String::num_uint64(contact.other);
    } else if (contact.with_robot) {
      item["with"] = "robot";
      item["other"] = index;
    } else if (index < ids_.size()) {
      item["with"] = "map";
      item["other"] = ids_[index];
    } else if (index < ids_.size() + door_ids_.size()) {
      item["with"] = "door";
      item["other"] = door_ids_[index - ids_.size()];
    } else {
      item["with"] = "obstacle";
      item["other"] = obstacle_ids_[index - ids_.size() - door_ids_.size()];
    }
    item["time"] = contact.time;
    result.push_back(item);
  }
  return result;
}
Array CadenceCollision::contacts(const PackedFloat64Array &states) {
  if (!configured_ || states.size() % 3 != 0 || !finite(states)) {
    UtilityFunctions::push_error("Collision contacts require a configured checker and finite poses");
    return {};
  }
  return contacts_to_array(contacts_at(geometry(), disc_, states.ptr(), static_cast<std::size_t>(states.size() / 3)));
}
Dictionary CadenceCollision::sweep(const PackedFloat64Array &states, const PackedFloat64Array &end_states,
  const PackedFloat64Array &velocities, const PackedByteArray &active, double dt, const PackedFloat64Array &legs) {
  const int64_t count = states.size() / 3;
  if (!configured_ || states.size() % 3 != 0 || end_states.size() != states.size()
      || velocities.size() != count * 2 || active.size() != count || !std::isfinite(dt) || dt <= 0
      || !finite(states) || !finite(end_states) || !finite(velocities) || !finite(legs) || legs.size() % 12 != 0) {
    UtilityFunctions::push_error("Collision sweep requires matching finite buffers and a positive dt");
    return {};
  }
  PackedFloat64Array next_states, next_velocities;
  PackedByteArray next_active = active;
  next_states.resize(states.size());
  next_velocities.resize(velocities.size());
  std::size_t evaluations = 0;
  std::vector<LegMotion> motions;
  for (int64_t i = 0; i < legs.size(); i += 12) {
    if ((legs[i + 10] != -1 && legs[i + 10] != 1) || legs[i + 11] < 0 || legs[i + 11] > 10000
        || legs[i + 11] != std::floor(legs[i + 11]) || legs[i + 4] < 0 || legs[i + 4] > 0.15
        || legs[i + 9] < 0 || legs[i + 9] > 0.15) {
      return {};
    }
    if (hits_legs_) {
      motions.push_back({legs[i], legs[i + 1], legs[i + 2], legs[i + 3], legs[i + 4], legs[i + 5],
        legs[i + 6], legs[i + 7], legs[i + 8], legs[i + 9], static_cast<int>(legs[i + 10]), static_cast<std::size_t>(legs[i + 11])});
    }
  }
  const std::vector<Contact> found = cadence::sweep(geometry(), disc_, states.ptr(), end_states.ptr(),
    velocities.ptr(), next_active.ptrw(), static_cast<std::size_t>(count), dt, next_states.ptrw(),
    next_velocities.ptrw(), &evaluations, motions);
  Dictionary result;
  result["states"] = next_states;
  result["velocities"] = next_velocities;
  result["active"] = next_active;
  result["contacts"] = contacts_to_array(found);
  result["evaluations"] = static_cast<int64_t>(evaluations);
  return result;
}
}
