#pragma once
#include "doors.hpp"
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

namespace cadence {
class CadenceDoors : public godot::RefCounted {
  GDCLASS(CadenceDoors, godot::RefCounted)
  godot::Dictionary indices_;
protected:
  static void _bind_methods();
public:
  std::vector<Door> doors;
  std::vector<godot::String> ids;
  godot::String configure(const godot::Dictionary &map);
  godot::Ref<CadenceDoors> fork() const;
  godot::String command(const godot::Dictionary &commands, bool reset);
  godot::Dictionary observation() const;
  bool advance(const godot::PackedFloat64Array &robots, const godot::PackedByteArray &active,
    const Disc &disc, const class PedestrianSimulation &people, double dt, bool &opened);
  std::vector<Box> obstacles() const;
};
}
