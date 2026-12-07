#include "collision.hpp"
#include "kinematics.hpp"
#include "pedestrians.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace cadence {
namespace {
constexpr double CELL_SIZE = 1.0;
constexpr double INF = std::numeric_limits<double>::infinity();

struct Motion {
  double base[3];
  double v, w, start, speed;
};
// A separation and an upper bound on how fast it can shrink; a zero bound means it never shrinks.
struct Gap {
  double distance, speed;
};
struct Mover {
  const StaticGeometry &geometry;
  const Disc &disc;
  std::vector<Motion> motions;
  std::vector<std::size_t> scratch;
  std::size_t evaluations = 0;
  // Writes the disc centre and the robot's heading at time t.
  void center(std::size_t robot, double t, double &x, double &y, double &yaw) const {
    const Motion &m = motions[robot];
    double pose[3];
    arc_pose(m.base, m.v, m.w, t - m.start, pose);
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    x = pose[0] + c * disc.center_x - s * disc.center_y;
    y = pose[1] + s * disc.center_x + c * disc.center_y;
    yaw = pose[2];
  }
  // Conservative advancement: no contact is possible within distance / speed in time, because
  // the bound holds until the end of the step.
  template <typename Evaluate>
  double advance(double t, double dt, Evaluate evaluate) {
    for (;;) {
      ++evaluations;
      const Gap gap = evaluate(t);
      if (gap.distance <= CONTACT_TOLERANCE) {
        return t;
      }
      if (t >= dt || gap.speed <= 0) {
        return INF;
      }
      t = std::min(dt, t + gap.distance / gap.speed);
    }
  }
  double first_static(std::size_t robot, double t0, double dt, std::size_t &box) {
    const Motion &m = motions[robot];
    double x, y, yaw;
    center(robot, t0, x, y, yaw);
    geometry.candidates(x, y, m.speed * (dt - t0) + disc.radius + CONTACT_TOLERANCE, scratch);
    if (scratch.empty()) {
      return INF;
    }
    const bool straight = m.w == 0;
    return advance(t0, dt, [&](double t) {
      center(robot, t, x, y, yaw);
      const double vx = m.v * std::cos(yaw), vy = m.v * std::sin(yaw);
      double nearest = INF;
      std::size_t kept = 0;
      for (std::size_t index : scratch) {
        double gx, gy;
        const double distance = geometry.distance(x, y, index, gx, gy) - disc.radius;
        if (distance < nearest) {
          nearest = distance;
          box = index;
        }
        // On a straight path the distance to a convex box is convex in time, so a box that is
        // not getting closer never will.
        if (!straight || distance <= CONTACT_TOLERANCE || gx * vx + gy * vy < 0) {
          scratch[kept++] = index;
        }
      }
      scratch.resize(kept);
      return Gap{nearest, scratch.empty() ? 0.0 : m.speed};
    });
  }
  double first_pair(std::size_t a, std::size_t b, double t0, double dt) {
    const Motion &first = motions[a], &second = motions[b];
    const double offset = std::hypot(disc.center_x, disc.center_y);
    const bool straight = first.w == 0 && second.w == 0;
    return advance(t0, dt, [&](double t) {
      double ax, ay, ayaw, bx, by, byaw;
      center(a, t, ax, ay, ayaw);
      center(b, t, bx, by, byaw);
      const double dx = ax - bx, dy = ay - by;
      const double distance = std::hypot(dx, dy) - 2 * disc.radius;
      const double rx = first.v * std::cos(ayaw) - second.v * std::cos(byaw);
      const double ry = first.v * std::sin(ayaw) - second.v * std::sin(byaw);
      // Straight relative motion keeps the centre distance convex in time.
      if (straight && dx * rx + dy * ry >= 0) {
        return Gap{distance, 0.0};
      }
      // Relative translation now, plus how far the headings can still turn before the step
      // ends, plus the rotation of the offset centres.
      const double speed = std::hypot(rx, ry)
        + (std::abs(first.v * first.w) + std::abs(second.v * second.w)) * (dt - t)
        + (std::abs(first.w) + std::abs(second.w)) * offset;
      return Gap{distance, speed};
    });
  }
  double first_leg(std::size_t robot, const LegMotion &leg, double t0, double dt) {
    const double speed = motions[robot].speed + leg_speed_bound(leg, dt);
    return advance(t0, dt, [&](double t) {
      double x, y, yaw;
      center(robot, t, x, y, yaw);
      const Point point = leg_position(leg, t, dt);
      return Gap{std::hypot(x - point.x, y - point.y) - disc.radius - LEG_RADIUS, speed};
    });
  }
};
}

StaticGeometry::StaticGeometry(std::vector<Box> boxes) : boxes_(std::move(boxes)) {
  if (boxes_.empty()) {
    return;
  }
  double low_x = INF, low_y = INF, high_x = -INF, high_y = -INF;
  for (const Box &box : boxes_) {
    const double extent_x = std::abs(box.cos_yaw) * box.half_x + std::abs(box.sin_yaw) * box.half_y;
    const double extent_y = std::abs(box.sin_yaw) * box.half_x + std::abs(box.cos_yaw) * box.half_y;
    min_x_.push_back(box.x - extent_x);
    min_y_.push_back(box.y - extent_y);
    max_x_.push_back(box.x + extent_x);
    max_y_.push_back(box.y + extent_y);
    low_x = std::min(low_x, min_x_.back());
    low_y = std::min(low_y, min_y_.back());
    high_x = std::max(high_x, max_x_.back());
    high_y = std::max(high_y, max_y_.back());
  }
  origin_x_ = low_x;
  origin_y_ = low_y;
  const double columns = std::floor((high_x - low_x) / CELL_SIZE) + 1;
  const double rows = std::floor((high_y - low_y) / CELL_SIZE) + 1;
  // Sparse layouts can put valid episode boxes far apart. Bound grid memory and scan their AABBs instead.
  if (columns * rows > 2000000) return;
  columns_ = static_cast<std::int64_t>(columns);
  rows_ = static_cast<std::int64_t>(rows);
  cells_.resize(static_cast<std::size_t>(columns_ * rows_));
  stamps_.assign(boxes_.size(), 0);
  for (std::size_t index = 0; index < boxes_.size(); ++index) {
    const auto first_x = static_cast<std::int64_t>((min_x_[index] - origin_x_) / CELL_SIZE);
    const auto last_x = std::min(columns_ - 1, static_cast<std::int64_t>((max_x_[index] - origin_x_) / CELL_SIZE));
    const auto first_y = static_cast<std::int64_t>((min_y_[index] - origin_y_) / CELL_SIZE);
    const auto last_y = std::min(rows_ - 1, static_cast<std::int64_t>((max_y_[index] - origin_y_) / CELL_SIZE));
    for (std::int64_t row = first_y; row <= last_y; ++row) {
      for (std::int64_t column = first_x; column <= last_x; ++column) {
        cells_[static_cast<std::size_t>(row * columns_ + column)].push_back(index);
      }
    }
  }
}
void StaticGeometry::candidates(double x, double y, double reach, std::vector<std::size_t> &output) const {
  output.clear();
  if (base_) base_->candidates(x, y, reach, output);
  const size_t offset = base_ ? base_->boxes_.size() : 0;
  const size_t first = output.size();
  if (boxes_.empty()) {
    return;
  }
  if (cells_.empty()) {
    for (size_t index = 0; index < boxes_.size(); ++index) {
      if (min_x_[index] <= x + reach && max_x_[index] >= x - reach
          && min_y_[index] <= y + reach && max_y_[index] >= y - reach) output.push_back(offset + index);
    }
    return;
  }
  const auto clamp_cell = [](double value, std::int64_t limit) {
    return static_cast<std::int64_t>(std::clamp(std::floor(value / CELL_SIZE), 0.0, static_cast<double>(limit - 1)));
  };
  if (x + reach < origin_x_ || y + reach < origin_y_
      || x - reach > origin_x_ + columns_ * CELL_SIZE || y - reach > origin_y_ + rows_ * CELL_SIZE) {
    return;
  }
  const std::int64_t first_x = clamp_cell(x - reach - origin_x_, columns_);
  const std::int64_t last_x = clamp_cell(x + reach - origin_x_, columns_);
  const std::int64_t first_y = clamp_cell(y - reach - origin_y_, rows_);
  const std::int64_t last_y = clamp_cell(y + reach - origin_y_, rows_);
  ++stamp_;
  for (std::int64_t row = first_y; row <= last_y; ++row) {
    for (std::int64_t column = first_x; column <= last_x; ++column) {
      for (std::size_t index : cells_[static_cast<std::size_t>(row * columns_ + column)]) {
        if (stamps_[index] == stamp_) {
          continue;
        }
        stamps_[index] = stamp_;
        if (min_x_[index] <= x + reach && max_x_[index] >= x - reach
            && min_y_[index] <= y + reach && max_y_[index] >= y - reach) {
          output.push_back(index + offset);
        }
      }
    }
  }
  std::sort(output.begin() + first, output.end());
}
double StaticGeometry::distance(double x, double y, std::size_t index, double &gx, double &gy) const {
  if (base_) {
    if (index < base_->boxes_.size()) return base_->distance(x,y,index,gx,gy);
    index -= base_->boxes_.size();
  }
  const Box &box = boxes_[index];
  const double dx = x - box.x, dy = y - box.y;
  const double u = box.cos_yaw * dx + box.sin_yaw * dy, v = -box.sin_yaw * dx + box.cos_yaw * dy;
  const double ou = std::copysign(std::max(std::abs(u) - box.half_x, 0.0), u);
  const double ov = std::copysign(std::max(std::abs(v) - box.half_y, 0.0), v);
  const double length = std::hypot(ou, ov);
  gx = length > 0 ? (box.cos_yaw * ou - box.sin_yaw * ov) / length : 0.0;
  gy = length > 0 ? (box.sin_yaw * ou + box.cos_yaw * ov) / length : 0.0;
  return length;
}

std::vector<Contact> contacts_at(const StaticGeometry &geometry, const Disc &disc,
  const double *states, std::size_t count) {
  Mover mover{geometry, disc, {}, {}, 0};
  for (std::size_t robot = 0; robot < count; ++robot) {
    mover.motions.push_back({{states[3 * robot], states[3 * robot + 1], states[3 * robot + 2]}, 0, 0, 0, 0});
  }
  std::vector<Contact> contacts;
  for (std::size_t robot = 0; robot < count; ++robot) {
    std::size_t box = 0;
    if (mover.first_static(robot, 0, 0, box) == 0) {
      contacts.push_back({robot, false, box, 0});
    }
    for (std::size_t other = robot + 1; other < count; ++other) {
      if (mover.first_pair(robot, other, 0, 0) == 0) {
        contacts.push_back({robot, true, other, 0});
      }
    }
  }
  return contacts;
}

std::vector<Contact> sweep(const StaticGeometry &geometry, const Disc &disc, const double *states,
  const double *end_states, const double *velocities, std::uint8_t *active, std::size_t count,
  double dt, double *next_states, double *next_velocities, std::size_t *evaluations,
  const std::vector<LegMotion> &legs) {
  Mover mover{geometry, disc, {}, {}, 0};
  const double offset = std::hypot(disc.center_x, disc.center_y);
  for (std::size_t robot = 0; robot < count; ++robot) {
    const double v = active[robot] ? velocities[2 * robot] : 0.0;
    const double w = active[robot] ? velocities[2 * robot + 1] : 0.0;
    mover.motions.push_back({{states[3 * robot], states[3 * robot + 1], states[3 * robot + 2]},
      v, w, 0, std::abs(v) + std::abs(w) * offset});
  }
  std::vector<Contact> contacts;
  std::vector<Contact> found;
  double t0 = 0;
  for (;;) {
    double best = INF;
    found.clear();
    const auto consider = [&](double time, Contact contact) {
      if (time < best) {
        best = time;
        found.clear();
      }
      if (time == best && time < INF) {
        contact.time = time;
        const bool duplicate = std::any_of(found.begin(), found.end(), [&](const Contact &previous) {
          return previous.robot == contact.robot && previous.with_robot == contact.with_robot
            && previous.with_pedestrian == contact.with_pedestrian && previous.other == contact.other;
        });
        if (!duplicate) {
          found.push_back(contact);
        }
      }
    };
    for (std::size_t robot = 0; robot < count; ++robot) {
      if (active[robot]) {
        std::size_t box = 0;
        const double time = mover.first_static(robot, t0, dt, box);
        consider(time, {robot, false, box, 0});
      }
    }
    for (std::size_t a = 0; a < count; ++a) {
      for (std::size_t b = a + 1; b < count; ++b) {
        if (!active[a] && !active[b]) {
          continue;
        }
        const double time = mover.first_pair(a, b, t0, dt);
        if (active[a]) {
          consider(time, {a, true, b, 0});
        }
        if (active[b]) {
          consider(time, {b, true, a, 0});
        }
      }
    }
    for (std::size_t robot = 0; robot < count; ++robot) {
      if (!active[robot]) {
        continue;
      }
      for (const LegMotion &leg : legs) {
        consider(mover.first_leg(robot, leg, t0, dt), {robot, false, leg.pedestrian, 0, true});
      }
    }
    if (best == INF) {
      break;
    }
    std::stable_sort(found.begin(), found.end(), [](const Contact &x, const Contact &y) { return x.robot < y.robot; });
    for (const Contact &contact : found) {
      if (!active[contact.robot]) {
        continue;
      }
      Motion &motion = mover.motions[contact.robot];
      double pose[3];
      arc_pose(motion.base, motion.v, motion.w, best - motion.start, pose);
      motion = {{pose[0], pose[1], pose[2]}, 0, 0, best, 0};
    }
    for (const Contact &contact : found) {
      active[contact.robot] = 0;
    }
    contacts.insert(contacts.end(), found.begin(), found.end());
    t0 = best;
  }
  for (std::size_t robot = 0; robot < count; ++robot) {
    const Motion &motion = mover.motions[robot];
    for (int axis = 0; axis < 3; ++axis) {
      next_states[3 * robot + axis] = active[robot] ? end_states[3 * robot + axis] : motion.base[axis];
    }
    next_velocities[2 * robot] = active[robot] ? velocities[2 * robot] : 0.0;
    next_velocities[2 * robot + 1] = active[robot] ? velocities[2 * robot + 1] : 0.0;
  }
  if (evaluations) {
    *evaluations = mover.evaluations;
  }
  return contacts;
}
}
