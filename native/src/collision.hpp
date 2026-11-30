#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace cadence {
// Separations at or below this distance in meters count as contact.
constexpr double CONTACT_TOLERANCE = 1e-6;

struct Box {
  double x, y, half_x, half_y, cos_yaw, sin_yaw;
};
// Circular footprint whose centre is offset from the robot's reference frame.
struct Disc {
  double radius, center_x, center_y;
};
// `other` is a box index when `with_robot` is false, and a robot index otherwise.
struct Contact {
  std::size_t robot;
  bool with_robot;
  std::size_t other;
  double time;
};

// Planar static geometry with a uniform-grid broadphase. Distances are from a point to the
// nearest box surface, and zero inside a box.
class StaticGeometry {
public:
  StaticGeometry() = default;
  explicit StaticGeometry(std::vector<Box> boxes);
  bool empty() const { return boxes_.empty(); }
  // Writes the indices of boxes whose bounds may lie within `reach` of (x, y).
  void candidates(double x, double y, double reach, std::vector<std::size_t> &output) const;
  // Returns the distance from (x, y) to box `index` and writes the unit direction from the box
  // towards the point, or zero inside the box.
  double distance(double x, double y, std::size_t index, double &gx, double &gy) const;
private:
  std::vector<Box> boxes_;
  std::vector<double> min_x_, min_y_, max_x_, max_y_;
  std::vector<std::vector<std::size_t>> cells_;
  double origin_x_ = 0, origin_y_ = 0;
  std::int64_t columns_ = 0, rows_ = 0;
  mutable std::vector<std::uint64_t> stamps_;
  mutable std::uint64_t stamp_ = 0;
};

// Returns every contact between robots and static geometry or other robots at the given poses.
std::vector<Contact> contacts_at(const StaticGeometry &geometry, const Disc &disc,
  const double *states, std::size_t count);

// Moves robots from `states` along constant (v, w) arcs for `dt` seconds and stops each robot at
// its first contact. Inactive robots stay at their pose as obstacles. `end_states` are the
// integrator's poses at `dt`, used unchanged for robots without contact. Robots that make contact
// are frozen at the contact pose with zero velocity and marked inactive. Contacts are returned in
// time order, then robot order; `time` is measured from the start of the step. `evaluations`,
// when given, receives the number of separation evaluations, a measure of the search cost.
std::vector<Contact> sweep(const StaticGeometry &geometry, const Disc &disc, const double *states,
  const double *end_states, const double *velocities, std::uint8_t *active, std::size_t count,
  double dt, double *next_states, double *next_velocities, std::size_t *evaluations = nullptr);
}
