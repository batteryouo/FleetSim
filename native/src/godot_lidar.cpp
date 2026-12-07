#include "godot_lidar.hpp"
#include "native_frames.hpp"
#include "pedestrians.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_point_query_parameters3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace cadence {
using namespace godot;
namespace {
constexpr uint32_t LIDAR_LAYER = 1;
constexpr uint32_t VALIDATION_LAYER = 2;
constexpr std::size_t SHAPES_PER_BODY = 64;
constexpr double TILE_SIZE = 8.0;
constexpr int64_t SINGLE_BOX_MAP_LIMIT = 512;
constexpr const char *JOLT_LIMIT = "physics/jolt_physics_3d/limits/max_bodies";

bool positive_finite(real_t value) {
  return std::isfinite(value) && value > 0;
}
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
struct Wall {
  double x, y, width, depth, yaw, lo, hi;
};
}

void CadenceLidar::_bind_methods() {
  ClassDB::bind_method(D_METHOD("configure", "map", "robot", "frame", "robot_ids", "obstacles"),
    &CadenceLidar::configure, DEFVAL(Array()), DEFVAL(Array()));
  ClassDB::bind_method(D_METHOD("error"), &CadenceLidar::error);
  ClassDB::bind_method(D_METHOD("scan_batch", "snapshot"), &CadenceLidar::scan_batch);
  ClassDB::bind_method(D_METHOD("close"), &CadenceLidar::close);
}
int CadenceLidar::configure(const Dictionary &map, const Dictionary &robot, const Basis &frame,
    const Array &robot_ids, const Array &obstacles) {
  close();
  error_ = "";
  auto fail = [this](Error code, const String &message) {
    close();
    error_ = message;
    UtilityFunctions::push_error(message);
    return code;
  };
  auto invalid = [&]() {
    return fail(ERR_INVALID_PARAMETER, "Lidar requires a valid compiled REP-103 map, robot spec, and orthonormal frame");
  };
  if (map.get("frame", "") != Variant("rep103") || map.get("primitives", Variant()).get_type() != Variant::ARRAY
      || robot.get("body", Variant()).get_type() != Variant::DICTIONARY
      || robot.get("footprint", Variant()).get_type() != Variant::DICTIONARY
      || robot.get("lidar", Variant()).get_type() != Variant::DICTIONARY
      || !frame.is_finite() || !frame.is_equal_approx(frame.orthonormalized()) || std::abs(frame.determinant() - 1) > 1e-5) {
    return invalid();
  }
  const Dictionary body = robot["body"], footprint = robot["footprint"], lidar = robot["lidar"];
  if (lidar.get("mount", Variant()).get_type() != Variant::DICTIONARY
      || footprint.get("center", Variant()).get_type() != Variant::DICTIONARY) {
    return invalid();
  }
  const Dictionary mount = lidar["mount"], center = footprint["center"];
  double lo, hi, radius, mount_yaw, beam_count;
  if (!field(body, "z_min", lo) || !field(body, "z_max", hi) || hi <= lo
      || !field(footprint, "radius", radius) || radius <= 0
      || !field(center, "x", center_x_) || !field(center, "y", center_y_)
      || !field(mount, "x", mount_x_) || !field(mount, "y", mount_y_) || !field(mount, "z", mount_z_)
      || !field(mount, "yaw", mount_yaw) || !field(lidar, "beam_count", beam_count)
      || beam_count < 2 || beam_count != std::floor(beam_count) || beam_count > std::numeric_limits<int32_t>::max()
      || !field(lidar, "angle_min", angle_min_) || !field(lidar, "angle_max", angle_max_) || angle_max_ <= angle_min_
      || !field(lidar, "range_min", range_min_) || !field(lidar, "range_max", range_max_)
      || range_min_ < 0 || range_max_ <= range_min_) {
    return invalid();
  }
  if (!positive_finite(static_cast<real_t>(radius)) || !positive_finite(static_cast<real_t>(hi - lo))) {
    return invalid();
  }
  Dictionary seen_ids;
  for (int64_t index = 0; index < robot_ids.size(); ++index) {
    if (robot_ids[index].get_type() != Variant::STRING || seen_ids.has(robot_ids[index])) {
      return invalid();
    }
    seen_ids[robot_ids[index]] = true;
  }
  std::map<std::tuple<double, double, int>, std::vector<Wall>> tiles;
  std::vector<std::vector<Wall>> batches;
  const Array primitives = map["primitives"];
  body_limit_ = ProjectSettings::get_singleton()->get_setting_with_override(JOLT_LIMIT);
  // Keep small maps on Jolt's single-box ray path when the space has room for them.
  doors_.instantiate();
  const String door_error = doors_->configure(map);
  if (!door_error.is_empty()) return fail(ERR_INVALID_PARAMETER,door_error);
  int64_t leaf_count = 0;
  for (const Door &door : doors_->doors) leaf_count += door.leaves.size();
  const bool batch = primitives.size() > SINGLE_BOX_MAP_LIMIT
    || primitives.size() + leaf_count + obstacles.size() + robot_ids.size() + 1 > body_limit_;
  for (int64_t index = 0; index < primitives.size(); ++index) {
    if (primitives[index].get_type() != Variant::DICTIONARY) {
      return invalid();
    }
    const Dictionary primitive = primitives[index];
    Wall wall;
    if (!pair(primitive.get("center", Variant()), wall.x, wall.y)
        || !pair(primitive.get("size", Variant()), wall.width, wall.depth) || wall.width <= 0 || wall.depth <= 0
        || !field(primitive, "yaw", wall.yaw) || !field(primitive, "z_min", wall.lo)
        || !field(primitive, "z_max", wall.hi) || wall.hi <= wall.lo) {
      return invalid();
    }
    // An oversized box would make the compound's broad-phase bounds span unrelated tiles.
    if (!batch || wall.width > TILE_SIZE || wall.depth > TILE_SIZE) {
      batches.push_back({wall});
    } else {
      const int height_band = wall.hi < mount_z_ ? -1 : (wall.lo > mount_z_ ? 1 : 0);
      tiles[{std::floor(wall.x / TILE_SIZE), std::floor(wall.y / TILE_SIZE), height_band}].push_back(wall);
    }
  }
  for (const auto &entry : tiles) {
    const auto &tile = entry.second;
    for (std::size_t start = 0; start < tile.size(); start += SHAPES_PER_BODY) {
      batches.emplace_back(tile.begin() + start, tile.begin() + std::min(start + SHAPES_PER_BODY, tile.size()));
    }
  }
  first_leaf_ = batches.size();
  for (const Door &door : doors_->doors) {
    for (const Leaf &leaf : door.leaves) {
      const Box b = leaf.pose(0);
      // Flush panel edges otherwise leave a numerical crack in single-precision ray queries.
      batches.push_back({{b.x,b.y,leaf.width+2*CONTACT_TOLERANCE,leaf.thickness,leaf.yaw,0,leaf.height}});
    }
  }
  first_obstacle_ = batches.size();
  for (int64_t i = 0; i < obstacles.size(); ++i) {
    if (obstacles[i].get_type() != Variant::ARRAY) return invalid();
    const Array obstacle = obstacles[i];
    if (obstacle.size() != 2 || obstacle[0].get_type() != Variant::STRING ||
        obstacle[1].get_type() != Variant::ARRAY) return invalid();
    const Array parts = obstacle[1];
    if (parts.is_empty()) return invalid();
    auto &walls = batches.emplace_back();
    for (int64_t j = 0; j < parts.size(); ++j) {
      if (parts[j].get_type() != Variant::ARRAY) return invalid();
      const Array part = parts[j];
      Wall wall;
      if (part.size() != 7 || !number(part[0], wall.x) || !number(part[1], wall.y)
          || !number(part[2], wall.width) || !number(part[3], wall.depth) || !number(part[4], wall.yaw)
          || !number(part[5], wall.lo) || !number(part[6], wall.hi)) return invalid();
      walls.push_back(wall);
    }
    obstacle_ids_.push_back(obstacle[0]);
  }
  const int64_t required = static_cast<int64_t>(batches.size()) + robot_ids.size() + 1; // The default area uses a slot.
  if (required > body_limit_) {
    if (obstacles.is_empty()) {
      return fail(ERR_INVALID_PARAMETER, String("Lidar needs {0} Jolt bodies including the default area, exceeding {1} ({2})")
        .format(Array::make(required, JOLT_LIMIT, body_limit_)));
    }
    return fail(ERR_INVALID_PARAMETER,
      String("Lidar needs {0} Jolt bodies ({1} obstacles) including the default area, exceeding {2} ({3})")
        .format(Array::make(required, obstacles.size(), JOLT_LIMIT, body_limit_)));
  }
  frame_ = frame;
  spec_ = robot.duplicate(true);
  body_z_ = lo + (hi - lo) / 2;
  increment_ = (angle_max_ - angle_min_) / (beam_count - 1);
  for (int64_t beam = 0; beam < static_cast<int64_t>(beam_count); ++beam) {
    const double angle = angle_min_ + beam * increment_ + mount_yaw;
    cosines_.push_back(std::cos(angle));
    sines_.push_back(std::sin(angle));
  }
  auto *server = PhysicsServer3D::get_singleton();
  space_ = server->space_create();
  if (!space_.is_valid() || !server->space_get_direct_state(space_)) {
    return fail(ERR_CANT_CREATE, "Lidar could not create or access its Jolt query space");
  }
  server->space_set_active(space_, true);
  Ref<CylinderShape3D> cylinder;
  cylinder.instantiate();
  if (cylinder.is_null() || !cylinder->get_rid().is_valid()) {
    return fail(ERR_CANT_CREATE, "Lidar could not create the robot cylinder shape");
  }
  cylinder->set_radius(radius);
  cylinder->set_height(hi - lo);
  cylinder->set_margin(0);
  robot_shape_ = cylinder;
  std::vector<std::vector<Vector3>> batch_centers;
  batch_centers.reserve(batches.size());
  for (const auto &walls : batches) {
    const RID body = create_body();
    if (!body.is_valid()) {
      return fail(ERR_CANT_CREATE, "Lidar could not create a Jolt static body");
    }
    walls_.push_back(body);
    const Wall &anchor = walls.front();
    const bool movable = walls_.size() > first_obstacle_;
    const bool single_box = walls.size() == 1 && !movable;
    const Transform3D transform = movable ? Transform3D() : single_box
      ? frames::wall_to_godot(frame_, anchor.x, anchor.y, anchor.lo + (anchor.hi - anchor.lo) / 2, anchor.yaw)
      : Transform3D(Basis(), frames::point_to_godot(frame_, anchor.x, anchor.y, 0));
    auto &centers = batch_centers.emplace_back();
    centers.reserve(walls.size());
    for (const Wall &wall : walls) {
      const auto size = frames::size_to_godot(frame_, wall.width, wall.depth, wall.hi - wall.lo);
      const auto pose = frames::wall_to_godot(frame_, wall.x, wall.y, wall.lo + (wall.hi - wall.lo) / 2, wall.yaw);
      if (!positive_finite(size.x) || !positive_finite(size.y) || !positive_finite(size.z) || !pose.is_finite()) {
        return fail(ERR_INVALID_PARAMETER, "Lidar box dimensions or transform are outside the physics precision range");
      }
      Ref<BoxShape3D> shape;
      shape.instantiate();
      if (shape.is_null() || !shape->get_rid().is_valid()) {
        return fail(ERR_CANT_CREATE, "Lidar could not create a Jolt box shape");
      }
      shape->set_size(size);
      shape->set_margin(0);
      shapes_.push_back(shape);
      auto local_pose = pose;
      local_pose.origin -= transform.origin;
      server->body_add_shape(body, shape->get_rid(), single_box ? Transform3D() : local_pose);
      centers.push_back(pose.origin);
    }
    attach_body(body, transform);
  }
  // Jolt flushes pending body additions at the first query. Let it insert the static bodies together.
  for (std::size_t i = 0; i < walls_.size(); ++i) {
    if (!verify_body(walls_[i], batch_centers[i])) {
      return fail(ERR_CANT_CREATE, "Lidar could not register every box shape in its Jolt static body");
    }
  }
  for (int64_t index = 0; index < robot_ids.size(); ++index) {
    const RID body = create_robot_body(Transform3D());
    if (!body.is_valid()) {
      return fail(ERR_CANT_CREATE, "Lidar could not register a robot body in its Jolt space");
    }
    robots_[robot_ids[index]] = body;
  }
  // Validate the entire robot budget now. Insert the actual proxies at their first snapshot poses.
  const Array validated_bodies = robots_.values();
  for (int64_t index = 0; index < validated_bodies.size(); ++index) {
    if (!verify_body(validated_bodies[index], {Vector3()})) {
      return fail(ERR_CANT_CREATE, "Lidar could not register a robot body in its Jolt space");
    }
  }
  for (int64_t index = 0; index < validated_bodies.size(); ++index) {
    server->free_rid(validated_bodies[index]);
  }
  robots_.clear();
  return OK;
}
RID CadenceLidar::create_body() {
  auto *server = PhysicsServer3D::get_singleton();
  const RID body = server->body_create();
  if (body.is_valid()) {
    server->body_set_mode(body, PhysicsServer3D::BODY_MODE_STATIC);
    server->body_set_collision_layer(body, LIDAR_LAYER);
    server->body_set_collision_mask(body, 0);
  }
  return body;
}
void CadenceLidar::attach_body(RID body, const Transform3D &transform) {
  auto *server = PhysicsServer3D::get_singleton();
  server->body_set_state(body, PhysicsServer3D::BODY_STATE_TRANSFORM, transform);
  server->body_set_space(body, space_);
}
bool CadenceLidar::verify_body(RID body, const std::vector<Vector3> &centers) {
  auto *server = PhysicsServer3D::get_singleton();
  server->body_set_collision_layer(body, VALIDATION_LAYER);
  // RID allocation and body_set_space do not confirm insertion into Jolt's query tree.
  // Isolate this body while verifying the index of every installed subshape.
  auto *direct = server->space_get_direct_state(space_);
  Ref<PhysicsPointQueryParameters3D> query;
  query.instantiate();
  query->set_collision_mask(VALIDATION_LAYER);
  const int count = static_cast<int>(centers.size());
  if (!direct || server->body_get_shape_count(body) != count) {
    return false;
  }
  for (int i = 0; i < count; ++i) {
    query->set_position(centers[i]);
    bool found = false;
    const auto hits = direct->intersect_point(query, count);
    for (int64_t j = 0; j < hits.size(); ++j) {
      const Dictionary hit = hits[j];
      if (hit["rid"] == Variant(body) && static_cast<int>(hit["shape"]) == i) {
        found = true;
        break;
      }
    }
    if (!found) {
      return false;
    }
  }
  server->body_set_collision_layer(body, LIDAR_LAYER);
  return true;
}
RID CadenceLidar::create_robot_body(const Transform3D &transform) {
  const RID body = create_body();
  if (!body.is_valid()) {
    return {};
  }
  auto *server = PhysicsServer3D::get_singleton();
  server->body_add_shape(body, robot_shape_->get_rid());
  attach_body(body, transform);
  return body;
}
TypedArray<Dictionary> CadenceLidar::scan_batch(const Dictionary &snapshot) {
  if (!space_.is_valid() || snapshot.get("robot_spec", Variant()) != Variant(spec_)
      || snapshot.get("ids", Variant()).get_type() != Variant::ARRAY
      || snapshot.get("poses", Variant()).get_type() != Variant::PACKED_FLOAT64_ARRAY) {
    UtilityFunctions::push_error("Lidar snapshot must match the configured robot spec and use float64 poses");
    return {};
  }
  const Array ids = snapshot["ids"];
  if (static_cast<int64_t>(walls_.size()) + ids.size() + 1 > body_limit_) {
    UtilityFunctions::push_error("Lidar snapshot exceeds the configured Jolt body limit");
    return {};
  }
  const PackedFloat64Array poses = snapshot["poses"];
  PackedFloat64Array legs;
  if (snapshot.has("pedestrian_legs")) {
    if (snapshot["pedestrian_legs"].get_type() != Variant::PACKED_FLOAT64_ARRAY) {
      UtilityFunctions::push_error("Lidar pedestrian_legs must be float64 xy pairs");
      return {};
    }
    legs = snapshot["pedestrian_legs"];
    if (legs.size() % 2 != 0) {
      return {};
    }
    for (int64_t i = 0; i < legs.size(); ++i) {
      if (!std::isfinite(legs[i])) {
        return {};
      }
    }
  }
  if (poses.size() != ids.size() * 3) {
    UtilityFunctions::push_error("Lidar requires three pose values per robot");
    return {};
  }
  Dictionary seen;
  for (int64_t index = 0; index < ids.size(); ++index) {
    if (ids[index].get_type() != Variant::STRING || seen.has(ids[index])) {
      UtilityFunctions::push_error("Lidar robot ids must be unique strings");
      return {};
    }
    seen[ids[index]] = true;
  }
  const double *state = poses.ptr();
  for (int64_t index = 0; index < poses.size(); ++index) {
    if (!std::isfinite(state[index])) {
      UtilityFunctions::push_error("Lidar poses must be finite");
      return {};
    }
  }
  auto *server = PhysicsServer3D::get_singleton();
  auto *direct = server->space_get_direct_state(space_);
  if (!direct) {
    UtilityFunctions::push_error("Lidar must run in a physics-safe execution context");
    return {};
  }
  if (!obstacle_ids_.is_empty()) {
    const Variant entry = snapshot.get("obstacles", {});
    if (entry.get_type() != Variant::DICTIONARY) return {};
    const Dictionary obstacles = entry;
    if (obstacles != obstacle_poses_) {
      if (obstacles.size() != obstacle_ids_.size()) return {};
      std::vector<Transform3D> transforms;
      for (int64_t i = 0; i < obstacle_ids_.size(); ++i) {
        const Variant value = obstacles.get(obstacle_ids_[i], {});
        if (value.get_type() != Variant::DICTIONARY) return {};
        const Dictionary obstacle = value;
        if (obstacle.get("pose", {}).get_type() != Variant::ARRAY) return {};
        const Array pose = obstacle["pose"];
        double x, y, yaw;
        if (pose.size() != 3 || !number(pose[0], x) || !number(pose[1], y) || !number(pose[2], yaw)) return {};
        const auto transform = frames::wall_to_godot(frame_, x, y, 0, std::remainder(yaw, 6.283185307179586));
        if (!transform.is_finite()) return {};
        transforms.push_back(transform);
      }
      for (size_t i = 0; i < transforms.size(); ++i) {
        server->body_set_state(walls_[first_obstacle_ + i], PhysicsServer3D::BODY_STATE_TRANSFORM, transforms[i]);
      }
      obstacle_poses_ = obstacles.duplicate(true);
    }
  }
  if (!doors_->doors.empty()) {
    if (snapshot.get("doors", {}).get_type() != Variant::DICTIONARY) return {};
    const Dictionary states = snapshot["doors"];
    size_t body = first_leaf_;
    for (size_t i = 0; i < doors_->doors.size(); ++i) {
      const Variant item = states.get(doors_->ids[i], {});
      double fraction;
      if (item.get_type() != Variant::DICTIONARY || !field(item,"fraction",fraction)
          || fraction < 0 || fraction > 1) return {};
      Door &door = doors_->doors[i];
      if (door.fraction == fraction) {
        body += door.leaves.size();
        continue;
      }
      door.fraction = fraction;
      for (const Leaf &leaf : door.leaves) {
        const Box b = leaf.pose(fraction);
        const auto pose = frames::wall_to_godot(frame_,b.x,b.y,leaf.height/2,leaf.yaw+fraction*leaf.turn);
        server->body_set_state(walls_[body++],PhysicsServer3D::BODY_STATE_TRANSFORM,pose);
      }
    }
  }
  const Array previous = robots_.keys();
  for (int64_t index = 0; index < previous.size(); ++index) {
    if (!seen.has(previous[index])) {
      server->free_rid(robots_[previous[index]]);
      robots_.erase(previous[index]);
    }
  }
  std::vector<std::pair<RID, Vector3>> new_bodies;
  // Static transforms are immediate for teleported query proxies; kinematic updates wait for a physics step.
  for (int64_t index = 0; index < ids.size(); ++index) {
    const double c = std::cos(state[index * 3 + 2]), s = std::sin(state[index * 3 + 2]);
    const double x = state[index * 3] + c * center_x_ - s * center_y_;
    const double y = state[index * 3 + 1] + s * center_x_ + c * center_y_;
    const Transform3D transform(Basis(), frames::point_to_godot(frame_, x, y, body_z_));
    if (!robots_.has(ids[index])) {
      const RID body = create_robot_body(transform);
      if (!body.is_valid()) {
        UtilityFunctions::push_error("Lidar could not register a robot body in its Jolt space");
        return {};
      }
      robots_[ids[index]] = body;
      new_bodies.emplace_back(body, transform.origin);
    } else {
      server->body_set_state(robots_[ids[index]], PhysicsServer3D::BODY_STATE_TRANSFORM, transform);
    }
  }
  for (const auto &entry : new_bodies) {
    if (!verify_body(entry.first, {entry.second})) {
      UtilityFunctions::push_error("Lidar could not register a robot body in its Jolt space");
      close();
      return {};
    }
  }
  TypedArray<Dictionary> scans;
  for (int64_t index = 0; index < ids.size(); ++index) {
    const double c = std::cos(state[index * 3 + 2]), s = std::sin(state[index * 3 + 2]);
    const double x = state[index * 3] + c * mount_x_ - s * mount_y_;
    const double y = state[index * 3 + 1] + s * mount_x_ + c * mount_y_;
    const Vector3 origin = frames::point_to_godot(frame_, x, y, mount_z_);
    Ref<PhysicsRayQueryParameters3D> query;
    query.instantiate();
    query->set_from(origin);
    TypedArray<RID> excluded;
    excluded.push_back(robots_[ids[index]]);
    query->set_exclude(excluded);
    query->set_collision_mask(LIDAR_LAYER);
    query->set_hit_from_inside(true);
    PackedFloat64Array ranges;
    ranges.resize(static_cast<int64_t>(cosines_.size()));
    double *output = ranges.ptrw();
    for (std::size_t beam = 0; beam < cosines_.size(); ++beam) {
      const double end_x = x + range_max_ * (c * cosines_[beam] - s * sines_[beam]);
      const double end_y = y + range_max_ * (s * cosines_[beam] + c * sines_[beam]);
      query->set_to(frames::point_to_godot(frame_, end_x, end_y, mount_z_));
      const Dictionary hit = direct->intersect_ray(query);
      double distance = hit.is_empty() ? std::numeric_limits<double>::infinity()
        : static_cast<double>(origin.distance_to(static_cast<Vector3>(hit["position"])));
      if (mount_z_ >= 0 && mount_z_ <= LEG_HEIGHT) {
        const double dx = c * cosines_[beam] - s * sines_[beam];
        const double dy = s * cosines_[beam] + c * sines_[beam];
        for (int64_t leg = 0; leg < legs.size(); leg += 2) {
          const double ox = legs[leg] - x, oy = legs[leg + 1] - y;
          const double along = ox * dx + oy * dy;
          const double perpendicular = ox * dy - oy * dx;
          const double discriminant = LEG_RADIUS * LEG_RADIUS - perpendicular * perpendicular;
          if (discriminant >= 0 && along + std::sqrt(discriminant) >= 0) {
            distance = std::min(distance, std::max(0.0, along - std::sqrt(discriminant)));
          }
        }
      }
      output[beam] = distance < range_min_ ? -std::numeric_limits<double>::infinity()
        : (distance > range_max_ ? std::numeric_limits<double>::infinity() : distance);
    }
    Dictionary scan;
    scan["robot_id"] = ids[index];
    scan["angle_min"] = angle_min_;
    scan["angle_max"] = angle_max_;
    scan["angle_increment"] = increment_;
    scan["range_min"] = range_min_;
    scan["range_max"] = range_max_;
    scan["ranges"] = ranges;
    scans.push_back(scan);
  }
  return scans;
}
void CadenceLidar::close() {
  auto *server = PhysicsServer3D::get_singleton();
  for (RID body : walls_) {
    server->free_rid(body);
  }
  const Array bodies = robots_.values();
  for (int64_t index = 0; index < bodies.size(); ++index) {
    server->free_rid(bodies[index]);
  }
  walls_.clear();
  obstacle_ids_.clear();
  obstacle_poses_ = Dictionary();
  doors_.unref();
  robots_.clear();
  shapes_.clear();
  robot_shape_.unref();
  cosines_.clear();
  sines_.clear();
  spec_.clear();
  if (space_.is_valid()) {
    server->free_rid(space_);
    space_ = RID();
  }
}
CadenceLidar::~CadenceLidar() {
  close();
}
}
