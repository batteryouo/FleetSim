#pragma once
#include "godot_doors.hpp"
#include <array>
#include <godot_cpp/variant/array.hpp>

namespace cadence {
struct ObstaclePart {
  Box box;
  double yaw, lo, hi;
};
struct PlacedObstacle {
  godot::String id;
  std::vector<ObstaclePart> parts;
};
class CadenceObstacles : public godot::RefCounted {
  GDCLASS(CadenceObstacles, godot::RefCounted)
  struct Type {
    godot::String name;
    std::vector<ObstaclePart> parts;
    Box bounds;
    bool lidar_transparent;
  };
  struct Instance {
    godot::String id;
    size_t type;
    std::vector<Box> regions;
    uint64_t key;
  };
  std::vector<Type> types_;
  std::vector<Instance> instances_;
  std::vector<ObstaclePart> fixed_;
  StaticGeometry fixed_geometry_;
  std::vector<Box> door_space_;
  std::vector<std::array<double, 2>> goals_;
  Disc disc_{};
  double body_lo_ = 0, body_hi_ = 0;
  bool observe_ = false;
protected:
  static void _bind_methods();
public:
  godot::String configure(const godot::Dictionary &map, const godot::Dictionary &robot,
    const godot::Ref<CadenceDoors> &doors, const godot::Dictionary &options);
  bool is_empty() const { return instances_.empty(); }
  bool observe() const { return observe_; }
  godot::Array lidar_shapes() const;
  godot::Dictionary place(int64_t seed, const godot::PackedFloat64Array &robots,
    const godot::Dictionary &explicit_poses) const;
  std::vector<PlacedObstacle> geometry(const godot::Dictionary &layout) const;
};
}
