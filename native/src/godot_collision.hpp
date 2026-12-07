#pragma once
#include "godot_obstacles.hpp"
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

namespace cadence {
class CadenceCollision : public godot::RefCounted {
  GDCLASS(CadenceCollision, godot::RefCounted)
  StaticGeometry geometry_, combined_;
  godot::PackedStringArray door_ids_, obstacle_ids_;
  std::vector<Box> obstacle_boxes_;
  double body_lo_ = 0, body_hi_ = 0;
  const StaticGeometry &geometry() const { return door_ids_.is_empty() && obstacle_ids_.is_empty() ? geometry_ : combined_; }
  Disc disc_{0, 0, 0};
  godot::PackedStringArray ids_;
  bool configured_ = false;
  bool hits_legs_ = false;
  godot::Array contacts_to_array(const std::vector<Contact> &contacts) const;
protected:
  static void _bind_methods();
public:
  int configure(const godot::Dictionary &map, const godot::Dictionary &robot);
  void set_doors(const godot::Ref<CadenceDoors> &doors);
  void set_episode(const godot::Ref<CadenceDoors> &doors, const godot::Ref<CadenceObstacles> &obstacles,
    const godot::Dictionary &layout);
  godot::Array contacts(const godot::PackedFloat64Array &states);
  godot::Dictionary sweep(const godot::PackedFloat64Array &states, const godot::PackedFloat64Array &end_states,
    const godot::PackedFloat64Array &velocities, const godot::PackedByteArray &active, double dt,
    const godot::PackedFloat64Array &legs);
};
}
