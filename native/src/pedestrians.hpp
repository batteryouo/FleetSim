#pragma once
#include "collision.hpp"
#include <memory>
#include <string>

namespace cadence {
void routing_profile(const char *path);
constexpr double PEDESTRIAN_RADIUS = 0.25;
constexpr double LEG_RADIUS = 0.06;
constexpr double LEG_HEIGHT = 0.85;
constexpr double LEG_OFFSET = 0.10;
constexpr double LEG_SWING = 0.15;
constexpr double GAIT_STRIDE = 1.3;
struct Point { double x = 0, y = 0; };
struct SpawnZone { Point center; double width, depth, yaw; };
struct PedestrianConfig {
  std::vector<Box> boxes;
  std::vector<Point> goals;
  std::vector<SpawnZone> zones;
  std::size_t count = 0;
  bool avoid_robots = false;
};
struct Pedestrian {
  Point position, velocity;
  double yaw = 0, phase = 0, amplitude = 0, speed = 0, pause = 0, stall_time = 0, progress_remaining = 0;
  std::uint64_t random_key = 0, random_counter = 0;
  bool idle = false;
  std::size_t goal = 0, waypoint = 0;
  std::vector<Point> route;
};
struct PedestrianMap;
// Value-type episode state; copies share only immutable map/navigation data.
class PedestrianSimulation {
  std::shared_ptr<const PedestrianMap> map_;
  bool choose_goal(Pedestrian &pedestrian, bool different = false) const;
public:
  std::vector<Pedestrian> agents;
  void set_doors(const std::vector<Box> &boxes, bool reset, bool opened, const std::vector<bool> &passable);
  bool configure(const PedestrianConfig &config, std::string &error);
  bool reset(std::uint64_t seed, const double *robots, std::size_t count, const Disc &disc, std::string &error);
  std::vector<LegMotion> advance(const double *robots, const std::uint8_t *active, std::size_t count,
    const Disc &disc, double dt);
  std::vector<LegMotion> legs() const;
};
// Evaluates the defined continuous leg path, including gait reversals and pose/stance changes.
Point leg_position(const LegMotion &leg, double t, double dt);
double leg_speed_bound(const LegMotion &leg, double dt);
}
