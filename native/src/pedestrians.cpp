#include "pedestrians.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_set>
#include <unordered_map>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <array>
#include <set>

namespace cadence {
static std::FILE *profile_file = nullptr;
void routing_profile(const char *path) {
  if (profile_file) std::fclose(profile_file);
  profile_file = path && *path ? std::fopen(path,"w") : nullptr;
}
namespace {
constexpr double PI = 3.14159265358979323846;
constexpr double GRID = 0.20;
constexpr double CLEARANCE = PEDESTRIAN_RADIUS + 0.002;
constexpr double GOAL_RADIUS = 0.6;
constexpr double STALL_SECONDS = 5.0;
constexpr double STALL_PROGRESS = 0.2;
constexpr double INF = std::numeric_limits<double>::infinity();
Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point a, double scale) { return {a.x * scale, a.y * scale}; }
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
double det(Point a, Point b) { return a.x * b.y - a.y * b.x; }
double length(Point a) { return std::hypot(a.x, a.y); }
Point unit(Point a) { const double n = length(a); return n > 0 ? a * (1 / n) : Point{1, 0}; }
double wrap(double yaw) { return std::remainder(yaw, 2 * PI); }
std::uint64_t mix(std::uint64_t x) {
  x = (x ^ (x >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
  x = (x ^ (x >> 27)) * UINT64_C(0x94d049bb133111eb);
  return x ^ (x >> 31);
}
double random(Pedestrian &agent) {
  const std::uint64_t bits = mix(agent.random_key + (++agent.random_counter) * UINT64_C(0x9e3779b97f4a7c15));
  return static_cast<double>(bits >> 11) * (1.0 / 9007199254740992.0);
}
std::uint64_t id_hash(std::size_t index) {
  std::uint64_t hash = UINT64_C(14695981039346656037);
  for (unsigned char c : std::string("pedestrian_") + std::to_string(index)) {
    hash = (hash ^ c) * UINT64_C(1099511628211);
  }
  return hash;
}
Point robot_center(const double *robots, std::size_t index, const Disc &disc) {
  const double yaw = robots[index * 3 + 2], c = std::cos(yaw), s = std::sin(yaw);
  return {robots[index * 3] + c * disc.center_x - s * disc.center_y,
    robots[index * 3 + 1] + s * disc.center_x + c * disc.center_y};
}
double remaining_distance(const Pedestrian &agent) {
  double remaining = 0;
  Point previous = agent.position;
  for (std::size_t waypoint = agent.waypoint; waypoint < agent.route.size(); ++waypoint) {
    remaining += length(agent.route[waypoint] - previous);
    previous = agent.route[waypoint];
  }
  return remaining;
}
// Exact entry time for linear relative motion, with a small positive separation margin.
double disc_entry(Point offset, Point velocity, double radius, double dt) {
  const double c = dot(offset, offset) - radius * radius;
  const double b = dot(offset, velocity), a = dot(velocity, velocity);
  if (b >= 0 || a == 0) {
    return dt;
  }
  if (c <= 0) {
    return 0;
  }
  const double discriminant = b * b - a * c;
  if (discriminant <= 0) {
    return dt;
  }
  return std::clamp(c / (-b + std::sqrt(discriminant)), 0.0, dt);
}
struct Plane { Point normal; double offset; };
Plane orca(Point position, Point velocity, Point other_position, Point other_velocity,
  double radius, double share, double dt) {
  const Point relative_position = other_position - position, relative_velocity = velocity - other_velocity;
  const double distance2 = dot(relative_position, relative_position), radius2 = radius * radius;
  Point direction, u;
  if (distance2 > radius2) {
    const Point w = relative_velocity - relative_position * 0.5;
    const double w2 = dot(w, w), projection = dot(w, relative_position);
    if (projection < 0 && projection * projection > radius2 * w2) {
      const Point normalized = unit(w);
      direction = {normalized.y, -normalized.x};
      u = normalized * (radius * 0.5 - std::sqrt(w2));
    } else {
      const double leg = std::sqrt(distance2 - radius2);
      if (det(relative_position, w) > 0) {
        direction = {(relative_position.x * leg - relative_position.y * radius) / distance2,
          (relative_position.x * radius + relative_position.y * leg) / distance2};
      } else {
        direction = {-(relative_position.x * leg + relative_position.y * radius) / distance2,
          -(-relative_position.x * radius + relative_position.y * leg) / distance2};
      }
      u = direction * dot(relative_velocity, direction) - relative_velocity;
    }
  } else {
    const Point w = relative_velocity - relative_position * (1 / dt);
    const Point normalized = unit(w);
    direction = {normalized.y, -normalized.x};
    u = normalized * (radius / dt - length(w));
  }
  const Point normal{-direction.y, direction.x};
  return {normal, dot(normal, velocity + u * share)};
}
// Fixed-order incremental 2D linear program within the speed circle.
Point solve(const std::vector<Plane> &planes, Point preferred, double speed) {
  Point result = length(preferred) > speed ? unit(preferred) * speed : preferred;
  for (std::size_t i = 0; i < planes.size(); ++i) {
    const Plane &plane = planes[i];
    if (dot(plane.normal, result) >= plane.offset - 1e-12) {
      continue;
    }
    if (std::abs(plane.offset) > speed) {
      return {};
    }
    const Point origin = plane.normal * plane.offset, tangent{-plane.normal.y, plane.normal.x};
    double lo = -std::sqrt(std::max(0.0, speed * speed - plane.offset * plane.offset)), hi = -lo;
    for (std::size_t j = 0; j < i; ++j) {
      const double denominator = dot(planes[j].normal, tangent);
      const double numerator = planes[j].offset - dot(planes[j].normal, origin);
      if (std::abs(denominator) < 1e-12) {
        if (numerator > 1e-12) {
          return {};
        }
      } else if (denominator > 0) {
        lo = std::max(lo, numerator / denominator);
      } else {
        hi = std::min(hi, numerator / denominator);
      }
    }
    if (lo > hi) {
      return {};
    }
    result = origin + tangent * std::clamp(dot(tangent, preferred - origin), lo, hi);
  }
  return result;
}
}

struct PedestrianMap {
  std::shared_ptr<const PedestrianMap> base;
  const PedestrianMap &grid() const { return base ? *base : *this; }
  static constexpr int TILE = 8;
  int tile(int index) const { return index/columns/TILE*columns + index%columns/TILE; }
  std::unordered_set<int> near_doors;
  std::vector<Box> door_boxes;
  std::shared_ptr<const PedestrianMap> door_map;
  // A memo belongs to one immutable door pose, including across episode forks.
  mutable std::unordered_map<int,std::shared_ptr<std::unordered_map<int,bool>>> door_edges;
  bool edge_clear(int index, int next, int direction) const {
    if (!base || !near_doors.count(tile(index))) return true;
    const int key = index*8 + direction;
    auto &cached = door_edges[tile(index)];
    if (!cached) cached = std::make_shared<std::unordered_map<int,bool>>();
    auto entry = cached->find(key);
    if (entry != cached->end()) return entry->second;
    const bool allowed = door_map->segment(cell(index),cell(next));
    cached->emplace(key,allowed);
    return allowed;
  }
  std::vector<bool> passable;
  std::shared_ptr<const std::vector<int>> components;
  std::vector<int> goal_anchors;
  void label_components() {
    auto labels = std::make_shared<std::vector<int>>(grid().free.size(),-1);
    std::vector<int> queue;
    constexpr int dx[] = {1,0,-1,0,1,-1,-1,1};
    constexpr int dy[] = {0,1,0,-1,1,1,-1,-1};
    int label = 0;
    for (size_t i=0; i<labels->size(); ++i) {
      if (!grid().free[i] || (*labels)[i]>=0 || (door_map && !door_map->clear(cell(int(i))))) continue;
      queue.clear();
      queue.push_back(int(i));
      (*labels)[i] = label;
      for (size_t head=0; head<queue.size(); ++head) {
        int at = queue[head];
        for (int d=0; d<8; ++d) {
          if (!(grid().edges[at] & (1<<d))) continue;
          int next = at+dy[d]*columns+dx[d];
          if ((*labels)[next]<0 && edge_clear(at,next,d)) {
            (*labels)[next]=label;
            queue.push_back(next);
          }
        }
      }
      ++label;
    }
    components = labels;
    if (!base) {
      goal_anchors.clear();
      for (Point goal : config.goals) goal_anchors.push_back(anchor(goal));
    } else {
      goal_anchors = base->goal_anchors;
      for (size_t i=0; i<config.goals.size(); ++i) {
        const int at = goal_anchors[i];
        if (at < 0 || !door_map->segment(config.goals[i],cell(at))) goal_anchors[i] = anchor(config.goals[i]);
      }
    }
  }
  bool connected(int a, int b) const {
    return a>=0 && b>=0 && (*components)[a]>=0 && (*components)[a]==(*components)[b];
  }
  PedestrianConfig config;
  StaticGeometry geometry;
  Point origin;
  int columns = 0, rows = 0;
  std::vector<std::uint8_t> free;
  std::vector<std::uint8_t> edges;
  Point cell(int index) const { return {origin.x + (index % columns) * GRID, origin.y + (index / columns) * GRID}; }
  bool clear(Point point, double radius = CLEARANCE) const {
    std::vector<std::size_t> boxes;
    geometry.candidates(point.x, point.y, radius, boxes);
    for (std::size_t box : boxes) {
      double gx, gy;
      if (geometry.distance(point.x, point.y, box, gx, gy) <= radius) {
        return false;
      }
    }
    return true;
  }
  double safe_time(Point position, Point velocity, double dt) const {
    const double speed = length(velocity);
    if (speed == 0) {
      return dt;
    }
    std::vector<std::size_t> boxes;
    geometry.candidates(position.x, position.y, speed * dt + CLEARANCE, boxes);
    double earliest = dt;
    for (std::size_t box : boxes) {
      double t = 0;
      for (;;) {
        double gx, gy;
        const Point point = position + velocity * t;
        const double gap = geometry.distance(point.x, point.y, box, gx, gy) - CLEARANCE;
        // Along a line, distance to a convex box cannot decrease again after its minimum.
        if (gx * velocity.x + gy * velocity.y >= 0) {
          break;
        }
        if (gap <= CONTACT_TOLERANCE) {
          earliest = std::min(earliest, t);
          break;
        }
        if (t >= earliest) {
          break;
        }
        t = std::min(earliest, t + gap / speed);
      }
    }
    return earliest;
  }
  bool segment(Point a, Point b) const {
    return clear(a) && clear(b) && safe_time(a, b - a, 1.0) == 1.0;
  }
  int anchor(Point point, bool exit = false) const {
    const int column = static_cast<int>(std::round((point.x - origin.x) / GRID));
    const int row = static_cast<int>(std::round((point.y - origin.y) / GRID));
    int best = -1;
    double nearest = INF;
    for (int dy = -3; dy <= 3; ++dy) {
      for (int dx = -3; dx <= 3; ++dx) {
        const int x = column + dx, y = row + dy;
        if (x < 0 || x >= columns || y < 0 || y >= rows) {
          continue;
        }
        const int index = y * columns + x;
        const double distance = length(cell(index) - point);
        if (grid().free[index] && distance < nearest && (exit
            ? clear(cell(index)) && safe_time(point,cell(index)-point,1)==1 : segment(point, cell(index)))) {
          best = index;
          nearest = distance;
        }
      }
    }
    return best;
  }
  std::vector<Point> route(Point start, Point goal) const {
    struct Profile {
      bool enabled = profile_file != nullptr;
      std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
      size_t expanded = 0, segments = 0;
      ~Profile() {
        if (enabled) {
          std::fprintf(profile_file,"ROUTE %zu %zu %.6f\n",expanded,segments,
          std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
          std::fflush(profile_file);
        }
      }
    } profile;
    if (base && !clear(goal)) return {};
    // A closing threshold can appear under an agent. Allow a separating exit.
    if (base && !clear(start)) {
      const int exit = anchor(start,true);
      if (exit < 0) return {};
      auto path = route(cell(exit),goal);
      if (!path.empty()) path.insert(path.begin(),cell(exit));
      return path;
    }
    if (segment(start, goal)) {
      return {goal};
    }
    const int source = anchor(start), target = anchor(goal);
    if (!connected(source,target)) {
      return {};
    }
    using Entry = std::tuple<double, double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    std::vector<double> cost(grid().free.size(), INF);
    std::vector<int> parent(grid().free.size(), -1);
    cost[source] = 0;
    open.emplace(length(cell(source) - goal), 0, source);
    constexpr int dx[] = {1, 0, -1, 0, 1, -1, -1, 1};
    constexpr int dy[] = {0, 1, 0, -1, 1, 1, -1, -1};
    while (!open.empty()) {
      const auto [estimate, travelled, index] = open.top();
      open.pop();
      (void)estimate;
      if (travelled != cost[index]) {
        continue;
      }
      ++profile.expanded;
      if (index == target) {
        std::vector<Point> reverse{goal};
        for (int current = target; current != -1; current = parent[current]) {
          reverse.push_back(cell(current));
        }
        std::reverse(reverse.begin(), reverse.end());
        std::vector<Point> simplified;
        Point previous = start;
        for (std::size_t next = 0; next < reverse.size();) {
          std::size_t farthest = next;
          size_t stride = 1;
          while (farthest + 1 < reverse.size()) {
            const size_t candidate = std::min(reverse.size()-1,next+stride);
            ++profile.segments;
            if (!segment(previous,reverse[candidate])) break;
            farthest = candidate;
            stride *= 2;
          }
          simplified.push_back(reverse[farthest]);
          previous = reverse[farthest];
          next = farthest + 1;
        }
        return simplified;
      }
      for (int direction = 0; direction < 8; ++direction) {
        if (!(grid().edges[index] & (1 << direction))) {
          continue;
        }
        const int next = index + dy[direction] * columns + dx[direction];
        const double candidate = travelled + (direction < 4 ? GRID : GRID * std::sqrt(2.0));
        if (candidate < cost[next]) {
          if (!edge_clear(index,next,direction)) continue;
          cost[next] = candidate;
          parent[next] = index;
          open.emplace(candidate + length(cell(next) - goal), candidate, next);
        }
      }
    }
    return {};
  }
};

Point leg_position(const LegMotion &leg, double t, double dt) {
  const double fraction = dt > 0 ? std::clamp(t / dt, 0.0, 1.0) : 0.0;
  const double yaw = leg.yaw0 + fraction * (leg.yaw1 - leg.yaw0);
  const double phase = leg.phase0 + fraction * (leg.phase1 - leg.phase0);
  const double amplitude = leg.amplitude0 + fraction * (leg.amplitude1 - leg.amplitude0);
  const double forward = leg.side * amplitude * std::sin(phase), lateral = leg.side * LEG_OFFSET;
  return {leg.x0 + fraction * (leg.x1 - leg.x0) + std::cos(yaw) * forward - std::sin(yaw) * lateral,
    leg.y0 + fraction * (leg.y1 - leg.y0) + std::sin(yaw) * forward + std::cos(yaw) * lateral};
}
double leg_speed_bound(const LegMotion &leg, double dt) {
  return (std::hypot(leg.x1 - leg.x0, leg.y1 - leg.y0)
    + std::abs(leg.yaw1 - leg.yaw0) * (LEG_OFFSET + LEG_SWING)
    + std::abs(leg.amplitude1 - leg.amplitude0)
    + LEG_SWING * std::abs(leg.phase1 - leg.phase0)) / dt;
}

bool PedestrianSimulation::configure(const PedestrianConfig &config, std::string &error) {
  auto map = std::make_shared<PedestrianMap>();
  map->config = config;
  map->config.boxes.clear();
  map->geometry = StaticGeometry(config.boxes);
  if (config.count == 0) {
    map_ = std::move(map);
    agents.clear();
    return true;
  }
  if (config.goals.empty()) {
    error = "Pedestrians require at least one point/door navigation goal";
    return false;
  }
  double lo_x = config.goals[0].x, hi_x = lo_x, lo_y = config.goals[0].y, hi_y = lo_y;
  const auto include = [&](double x, double y) {
    lo_x = std::min(lo_x, x); hi_x = std::max(hi_x, x);
    lo_y = std::min(lo_y, y); hi_y = std::max(hi_y, y);
  };
  for (Point goal : config.goals) {
    include(goal.x, goal.y);
  }
  for (const SpawnZone &zone : config.zones) {
    const double extent = std::hypot(zone.width, zone.depth) / 2;
    include(zone.center.x - extent, zone.center.y - extent);
    include(zone.center.x + extent, zone.center.y + extent);
  }
  for (const Box &box : config.boxes) {
    const double x = std::abs(box.cos_yaw) * box.half_x + std::abs(box.sin_yaw) * box.half_y;
    const double y = std::abs(box.sin_yaw) * box.half_x + std::abs(box.cos_yaw) * box.half_y;
    include(box.x - x, box.y - y); include(box.x + x, box.y + y);
  }
  map->origin = {lo_x - 1, lo_y - 1};
  const double columns = std::ceil((hi_x - lo_x + 2) / GRID) + 1;
  const double rows = std::ceil((hi_y - lo_y + 2) / GRID) + 1;
  if (!std::isfinite(columns * rows) || columns * rows > 2000000) {
    error = "Pedestrian navigation grid exceeds 2000000 cells at 0.20 m resolution";
    return false;
  }
  map->columns = static_cast<int>(columns); map->rows = static_cast<int>(rows);
  map->free.resize(map->columns * map->rows);
  map->edges.resize(map->free.size());
  for (std::size_t index = 0; index < map->free.size(); ++index) {
    map->free[index] = map->clear(map->cell(static_cast<int>(index)));
  }
  constexpr int dx[] = {1, 0, -1, 0, 1, -1, -1, 1};
  constexpr int dy[] = {0, 1, 0, -1, 1, 1, -1, -1};
  for (int y = 0; y < map->rows; ++y) {
    for (int x = 0; x < map->columns; ++x) {
      const int index = y * map->columns + x;
      if (!map->free[index]) {
        continue;
      }
      for (int direction = 0; direction < 8; ++direction) {
        const int nx = x + dx[direction], ny = y + dy[direction];
        if (nx >= 0 && nx < map->columns && ny >= 0 && ny < map->rows) {
          const int neighbor = ny * map->columns + nx;
          if (map->free[neighbor] && map->segment(map->cell(index), map->cell(neighbor))) {
            map->edges[index] |= 1 << direction;
          }
        }
      }
    }
  }
  for (Point goal : config.goals) {
    if (!map->clear(goal) || map->anchor(goal) < 0) {
      error = "A pedestrian navigation goal has no body-clear grid connection";
      return false;
    }
  }
  map->label_components();
  map_ = std::move(map);
  agents.clear();
  return true;
}
void PedestrianSimulation::set_doors(const std::vector<Box> &boxes, bool reset, bool opened, const std::vector<bool> &passable) {
  if (!map_->config.count || boxes.empty()) return;
  std::vector<Box> affected_boxes;
  auto next = std::make_shared<PedestrianMap>();
  next->base = map_->base ? map_->base : map_;
  next->config = map_->config;
  next->columns = map_->columns;
  next->rows = map_->rows;
  next->origin = map_->origin;
  next->geometry = StaticGeometry(boxes);
  next->door_boxes = boxes;
  auto door_map = std::make_shared<PedestrianMap>();
  door_map->geometry = StaticGeometry(boxes);
  next->door_map = door_map;
  next->geometry.overlay(next->base->geometry);
  // Only edges near doors need a live clearance check. Static cells stay shared.
  for (const auto &box : boxes) {
    const double reach = std::hypot(box.half_x,box.half_y)+CLEARANCE+2*GRID;
    const auto index = [](double v, double origin, int size) {
      return int(std::clamp((v-origin)/GRID,0.0,double(size-1))) / PedestrianMap::TILE;
    };
    for (int y=index(box.y-reach,next->origin.y,next->rows); y<=index(box.y+reach,next->origin.y,next->rows); ++y) {
      for (int x=index(box.x-reach,next->origin.x,next->columns); x<=index(box.x+reach,next->origin.x,next->columns); ++x)
        next->near_doors.insert(y*next->columns+x);
    }
  }
  if (map_->base) {
    std::unordered_set<int> changed_tiles;
    auto key = [](const Box &a) {
      return std::array<double,6>{a.x,a.y,a.half_x,a.half_y,a.cos_yaw,a.sin_yaw};
    };
    auto changed = [&](const std::vector<Box> &from, const std::vector<Box> &to) {
      std::set<std::array<double,6>> other;
      for (const Box &box : to) other.insert(key(box));
      for (const Box &box : from) {
        if (other.count(key(box))) continue;
        affected_boxes.push_back(box);
        const double reach = std::hypot(box.half_x,box.half_y)+CLEARANCE+2*GRID;
        for (int y=std::max(0,int((box.y-reach-next->origin.y)/GRID)/PedestrianMap::TILE);
             y<=std::min(next->rows-1,int((box.y+reach-next->origin.y)/GRID))/PedestrianMap::TILE; ++y) {
          for (int x=std::max(0,int((box.x-reach-next->origin.x)/GRID)/PedestrianMap::TILE);
               x<=std::min(next->columns-1,int((box.x+reach-next->origin.x)/GRID))/PedestrianMap::TILE; ++x)
            changed_tiles.insert(y*next->columns+x);
        }
      }
    };
    changed(map_->door_boxes,boxes);
    changed(boxes,map_->door_boxes);
    for (const auto &entry : map_->door_edges) {
      if (!changed_tiles.count(entry.first)) next->door_edges.insert(entry);
    }
  }
  const bool topology = reset || map_->passable != passable;
  next->passable = passable;
  if (topology) next->label_components();
  else {
    next->components = map_->components;
    next->goal_anchors = map_->goal_anchors;
  }
  map_ = std::move(next);
  if (reset) return;
  PedestrianMap moving;
  moving.geometry = StaticGeometry(std::move(affected_boxes));
  for (Pedestrian &p : agents) {
    if (p.idle && !topology) continue;
    bool replan = p.route.empty() || !moving.clear(map_->config.goals[p.goal]);
    Point previous = p.position;
    for (size_t i=p.waypoint; !replan && i<p.route.size(); ++i) {
      replan = !moving.segment(previous,p.route[i]);
      previous = p.route[i];
    }
    if (!replan) {
      if (opened && p.waypoint+1<p.route.size() &&
          length(map_->config.goals[p.goal]-p.position)<8 &&
          map_->segment(p.position,map_->config.goals[p.goal])) {
        p.route = {map_->config.goals[p.goal]};
        p.waypoint = 0;
      }
      continue;
    }
    auto path = map_->route(p.position,map_->config.goals[p.goal]);
    if (!replan) {
      double distance = 0;
      previous = p.position;
      for (Point waypoint : path) {
        distance += length(waypoint-previous);
        previous = waypoint;
      }
      if (path.empty() || distance >= remaining_distance(p)-GRID) continue;
    }
    p.route = std::move(path);
    p.waypoint = 0;
    if (p.route.empty()) choose_goal(p,true);
    else p.idle = false;
    p.progress_remaining = remaining_distance(p);
  }
}

bool PedestrianSimulation::choose_goal(Pedestrian &agent, bool different) const {
  const auto &goals = map_->config.goals;
  const int source = map_->anchor(agent.position,true);
  std::vector<size_t> reachable;
  for (size_t i=0; i<goals.size(); ++i) {
    if (map_->connected(source,map_->goal_anchors[i]) && map_->clear(goals[i])) reachable.push_back(i);
  }
  if (reachable.empty()) {
    agent.idle = true;
    agent.route.clear();
    agent.velocity = {};
    return false;
  }
  const std::size_t first = static_cast<std::size_t>(random(agent) * reachable.size());
  for (bool allow_occupied : {false, true}) {
    for (std::size_t offset = 0; offset < reachable.size(); ++offset) {
      const std::size_t next = reachable[(first + offset) % reachable.size()];
      if (different && goals.size() > 1 && next == agent.goal) {
        continue;
      }
      if (goals.size() > 1 && length(goals[next] - agent.position) < 0.08) {
        continue;
      }
      if (!allow_occupied && std::any_of(agents.begin(), agents.end(), [&](const Pedestrian &other) {
          return other.pause > 0 && length(other.position - goals[next]) <= GOAL_RADIUS;
        })) {
        continue;
      }
      auto route = map_->route(agent.position, goals[next]);
      if (!route.empty()) {
        agent.idle = false;
        agent.goal = next;
        agent.route = std::move(route);
        agent.waypoint = 0;
        agent.progress_remaining = remaining_distance(agent);
        agent.stall_time = 0;
        return true;
      }
    }
  }
  agent.idle = true;
  agent.route.clear();
  agent.velocity = {};
  return false;
}
bool PedestrianSimulation::reset(std::uint64_t seed, const double *robots, std::size_t count,
  const Disc &disc, std::string &error) {
  agents.clear();
  for (std::size_t index = 0; index < map_->config.count; ++index) {
    Pedestrian agent;
    agent.random_key = mix(seed ^ id_hash(index));
    agent.speed = 0.8 + 0.6 * random(agent);
    bool accepted = false;
    for (int attempt = 0; attempt < 4096; ++attempt) {
      if (map_->config.zones.empty()) {
        agent.position = map_->config.goals[static_cast<std::size_t>(random(agent) * map_->config.goals.size())];
      } else {
        const SpawnZone &zone = map_->config.zones[static_cast<std::size_t>(random(agent) * map_->config.zones.size())];
        const double x = (random(agent) - 0.5) * zone.width, y = (random(agent) - 0.5) * zone.depth;
        agent.position = {zone.center.x + std::cos(zone.yaw) * x - std::sin(zone.yaw) * y,
          zone.center.y + std::sin(zone.yaw) * x + std::cos(zone.yaw) * y};
      }
      if (!map_->clear(agent.position)) {
        continue;
      }
      bool overlap = false;
      for (std::size_t robot = 0; robot < count; ++robot) {
        overlap |= length(agent.position - robot_center(robots, robot, disc)) <= PEDESTRIAN_RADIUS + disc.radius + 0.002;
      }
      for (const Pedestrian &other : agents) {
        overlap |= length(agent.position - other.position) <= 2 * PEDESTRIAN_RADIUS + 0.002;
      }
      if (!overlap) {
        choose_goal(agent);
        accepted = true;
        break;
      }
    }
    if (!accepted) {
      error = "Cannot sample non-overlapping, routable pedestrian spawns in 4096 attempts per id";
      return false;
    }
    agent.yaw = !agent.route.empty() && length(agent.route[0] - agent.position) > 0 ? std::atan2(agent.route[0].y - agent.position.y,
      agent.route[0].x - agent.position.x) : 0;
    agents.push_back(std::move(agent));
  }
  return true;
}
std::vector<LegMotion> PedestrianSimulation::legs() const {
  std::vector<LegMotion> output;
  for (std::size_t i = 0; i < agents.size(); ++i) {
    const Pedestrian &p = agents[i];
    for (int side : {-1, 1}) {
      output.push_back({p.position.x, p.position.y, p.yaw, p.phase, p.amplitude,
        p.position.x, p.position.y, p.yaw, p.phase, p.amplitude, side, i});
    }
  }
  return output;
}
std::vector<LegMotion> PedestrianSimulation::advance(const double *robots, const std::uint8_t *active,
  std::size_t count, const Disc &disc, double dt) {
  std::vector<Point> velocities(agents.size());
  for (std::size_t i = 0; i < agents.size(); ++i) {
    Pedestrian &p = agents[i];
    if (p.idle) continue;
    if (p.pause > 0) {
      p.pause = std::max(0.0, p.pause - dt);
      if (p.pause == 0) {
        choose_goal(p, true);
      }
      continue;
    }
    const bool reached = length(map_->config.goals[p.goal] - p.position) <= GOAL_RADIUS
      && map_->segment(p.position, map_->config.goals[p.goal]);
    while (p.waypoint < p.route.size() && length(p.route[p.waypoint] - p.position) < 0.03) {
      ++p.waypoint;
    }
    if (reached || p.waypoint == p.route.size()) {
      p.pause = 1 + 4 * random(p);
      p.stall_time = 0;
      continue;
    }
    const double remaining = remaining_distance(p);
    if (p.progress_remaining - remaining >= STALL_PROGRESS) {
      p.progress_remaining = remaining;
      p.stall_time = 0;
    } else {
      p.stall_time += dt;
      if (p.stall_time >= STALL_SECONDS) {
        choose_goal(p, true);
        p.progress_remaining = remaining_distance(p);
        p.stall_time = 0;
      }
    }
    if (p.idle) continue;
    const Point target = p.route[p.waypoint] - p.position;
    Point preferred = unit(target) * std::min(p.speed, length(target) / dt);
    std::vector<Plane> planes;
    std::vector<std::size_t> boxes;
    map_->geometry.candidates(p.position.x, p.position.y, p.speed * 2 + CLEARANCE, boxes);
    for (std::size_t box : boxes) {
      double nx, ny;
      const double distance = map_->geometry.distance(p.position.x, p.position.y, box, nx, ny);
      // Distance to a convex box is convex along a line; the tangent plane is a safe lower bound.
      planes.push_back({{nx, ny}, -(distance - CLEARANCE) / 0.5});
    }
    for (std::size_t other = 0; other < agents.size(); ++other) {
      if (other != i && length(agents[other].position - p.position) < 6) {
        planes.push_back(orca(p.position, p.velocity, agents[other].position, agents[other].velocity,
          2 * PEDESTRIAN_RADIUS + 0.004, agents[other].pause > 0 ? 1.0 : 0.5, dt));
      }
    }
    for (std::size_t robot = 0; robot < count; ++robot) {
      if (!active[robot] || map_->config.avoid_robots) {
        const Point center = robot_center(robots, robot, disc);
        const double distance = length(center - p.position), radius = PEDESTRIAN_RADIUS + disc.radius + 0.004;
        if (distance < radius) {
          const Point escape = unit(p.position - center);
          planes.push_back({escape, 0});
          preferred = escape * p.speed;
        } else if (distance < 6) {
          planes.push_back(orca(p.position, p.velocity, center, {}, radius, 1, dt));
          if (distance < 2 && dot(unit(target), center - p.position) > 0) {
            const Point heading = unit(target);
            preferred = preferred + Point{heading.y, -heading.x} * (0.5 * p.speed);
          }
        }
      }
    }
    velocities[i] = solve(planes, preferred, p.speed);
  }
  // Swept feasibility guards retain separation even when ORCA constraints are infeasible.
  std::vector<double> scales(agents.size(), 1.0);
  const auto fraction = [dt](double safe) {
    return safe < dt ? std::max(0.0, safe / dt - 1e-8) : 1.0;
  };
  for (std::size_t i = 0; i < agents.size(); ++i) {
    double safe = map_->safe_time(agents[i].position, velocities[i], dt);
    for (std::size_t robot = 0; robot < count; ++robot) {
      if (!active[robot] || map_->config.avoid_robots) {
        const Point offset = agents[i].position - robot_center(robots, robot, disc);
        // A newly frozen robot may already overlap the navigation envelope; allow escape.
        safe = std::min(safe, disc_entry(offset, velocities[i],
          PEDESTRIAN_RADIUS + disc.radius + 0.001, dt));
      }
    }
    scales[i] = fraction(safe);
  }
  const auto pair_time = [&](std::size_t i, std::size_t j) {
    return disc_entry(agents[i].position - agents[j].position,
      velocities[i] * scales[i] - velocities[j] * scales[j], 2 * PEDESTRIAN_RADIUS + 0.001, dt);
  };
  for (int iteration = 0; iteration < 32; ++iteration) {
    bool changed = false;
    for (std::size_t i = 0; i < agents.size(); ++i) {
      for (std::size_t j = i + 1; j < agents.size(); ++j) {
        const double factor = fraction(pair_time(i, j));
        if (factor < 1) {
          scales[i] *= factor;
          scales[j] *= factor;
          changed = true;
        }
      }
    }
    if (!changed) {
      break;
    }
  }
  // Stopping a conflicting pair can create a new conflict with its neighbors. Each fallback
  // pass stops at least one additional agent, so unrelated components retain their velocities.
  for (;;) {
    bool changed = false;
    for (std::size_t i = 0; i < agents.size(); ++i) {
      for (std::size_t j = i + 1; j < agents.size(); ++j) {
        if ((scales[i] > 0 || scales[j] > 0) && pair_time(i, j) < dt) {
          scales[i] = scales[j] = 0;
          changed = true;
        }
      }
    }
    if (!changed) {
      break;
    }
  }
  auto output = legs();
  for (std::size_t i = 0; i < agents.size(); ++i) {
    Pedestrian &p = agents[i];
    p.velocity = velocities[i] * scales[i];
    p.position = p.position + p.velocity * dt;
    const double distance = length(p.velocity) * dt;
    if (distance > 1e-12) {
      p.yaw = wrap(std::atan2(p.velocity.y, p.velocity.x));
      p.phase += 2 * PI * distance / GAIT_STRIDE;
      p.amplitude = LEG_SWING;
    } else {
      p.amplitude = 0;
    }
    for (std::size_t j = i * 2; j < i * 2 + 2; ++j) {
      LegMotion &leg = output[j];
      leg.x1 = p.position.x; leg.y1 = p.position.y;
      leg.yaw1 = leg.yaw0 + wrap(p.yaw - leg.yaw0);
      leg.phase1 = p.phase; leg.amplitude1 = p.amplitude;
    }
  }
  return output;
}
}
