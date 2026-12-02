#pragma once
#include "collision.hpp"
#include <algorithm>
#include <cmath>

namespace cadence {
struct Leaf {
  double x, y, width, thickness, height, yaw, turn, dx, dy;
  Box pose(double fraction) const {
    const double angle = yaw + turn * fraction, c = std::cos(angle), s = std::sin(angle);
    return {x + dx * fraction + c * width / 2, y + dy * fraction + s * width / 2,
      width / 2, thickness / 2, c, s};
  }
  bool obstructed(double from, double to, double px, double py, double radius) const {
    const double middle = (from + to) / 2;
    const Box box = pose(middle);
    const double u = (px - box.x) * box.cos_yaw + (py - box.y) * box.sin_yaw;
    const double v = (py - box.y) * box.cos_yaw - (px - box.x) * box.sin_yaw;
    const double gap = std::hypot(std::max(0.0, std::abs(u) - box.half_x),
      std::max(0.0, std::abs(v) - box.half_y)) - radius - CONTACT_TOLERANCE;
    // Every corner is at most this far from its midpoint pose throughout the interval.
    const double bound = std::abs(to - from) * .5 *
      (std::hypot(dx, dy) + std::abs(turn) * std::hypot(width, thickness / 2));
    if (gap > bound) return false;
    if (gap <= 0 || bound <= CONTACT_TOLERANCE || middle == from || middle == to) return true;
    return obstructed(from, middle, px, py, radius) || obstructed(middle, to, px, py, radius);
  }
};
struct Door {
  Box threshold;
  std::vector<Leaf> leaves;
  double open_seconds, close_seconds;
  bool default_open;
  double fraction = 0;
  bool target = false, blocked = false;
};
}
