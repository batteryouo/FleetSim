#pragma once
#include "collision.hpp"
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

namespace cadence {
class CadenceCollision : public godot::RefCounted {
  GDCLASS(CadenceCollision, godot::RefCounted)
  StaticGeometry geometry_;
  Disc disc_{0, 0, 0};
  godot::PackedStringArray ids_;
  bool configured_ = false;
  bool hits_legs_ = false;
  godot::Array contacts_to_array(const std::vector<Contact> &contacts) const;
protected:
  static void _bind_methods();
public:
  int configure(const godot::Dictionary &map, const godot::Dictionary &robot);
  godot::Array contacts(const godot::PackedFloat64Array &states);
  godot::Dictionary sweep(const godot::PackedFloat64Array &states, const godot::PackedFloat64Array &end_states,
    const godot::PackedFloat64Array &velocities, const godot::PackedByteArray &active, double dt,
    const godot::PackedFloat64Array &legs);
};
}
