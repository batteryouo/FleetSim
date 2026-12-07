#include "godot_collision.hpp"
#include "godot_doors.hpp"
#include "godot_kinematics.hpp"
#include "godot_lidar.hpp"
#include "godot_obstacles.hpp"
#include "godot_pedestrians.hpp"
#include <gdextension_interface.h>
#include <godot_cpp/godot.hpp>

namespace {
void initialize(godot::ModuleInitializationLevel level) {
  if (level == godot::MODULE_INITIALIZATION_LEVEL_SCENE) {
    godot::ClassDB::register_class<cadence::CadenceKinematics>();
    godot::ClassDB::register_class<cadence::CadenceDoors>();
    godot::ClassDB::register_class<cadence::CadenceObstacles>();
    godot::ClassDB::register_class<cadence::CadenceLidar>();
    godot::ClassDB::register_class<cadence::CadenceCollision>();
    godot::ClassDB::register_class<cadence::CadencePedestrians>();
  }
}
void uninitialize(godot::ModuleInitializationLevel) {}
}

extern "C" GDExtensionBool GDE_EXPORT cadence_library_init(
  GDExtensionInterfaceGetProcAddress get_proc_address,
  GDExtensionClassLibraryPtr library, GDExtensionInitialization *initialization) {
  godot::GDExtensionBinding::InitObject binding(get_proc_address, library, initialization);
  binding.register_initializer(initialize);
  binding.register_terminator(uninitialize);
  binding.set_minimum_library_initialization_level(godot::MODULE_INITIALIZATION_LEVEL_SCENE);
  return binding.init();
}
