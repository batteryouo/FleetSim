#pragma once
#include "pedestrians.hpp"
#include "godot_obstacles.hpp"
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>

namespace cadence {
class CadencePedestrians : public godot::RefCounted {
  GDCLASS(CadencePedestrians, godot::RefCounted)
  PedestrianSimulation simulation_;
  std::shared_ptr<const std::vector<Box>> obstacle_boxes_;
  std::vector<Box> episode_boxes(const CadenceDoors &doors) const;
  Disc disc_{0, 0, 0};
  godot::String error_;
  bool configured_ = false;
protected:
  static void _bind_methods();
public:
  int configure(const godot::Dictionary &map, const godot::Dictionary &robot, const godot::Dictionary &options);
  godot::Ref<CadencePedestrians> fork() const;
  bool reset(int64_t seed, const godot::PackedFloat64Array &robots);
  godot::PackedFloat64Array advance(const godot::PackedFloat64Array &robots,
    const godot::PackedByteArray &active, double dt);
  void reset_doors(const godot::Ref<CadenceDoors> &doors);
  void set_obstacles(const godot::Ref<CadenceObstacles> &obstacles, const godot::Dictionary &layout);
  bool advance_doors(const godot::Ref<CadenceDoors> &doors, const godot::PackedFloat64Array &robots,
    const godot::PackedByteArray &active, double dt);
  godot::PackedFloat64Array legs() const;
  godot::Dictionary observation() const;
  godot::String error() const { return error_; }
};
}
