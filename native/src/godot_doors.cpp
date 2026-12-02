#include "godot_doors.hpp"
#include "pedestrians.hpp"
#include <godot_cpp/core/class_db.hpp>

namespace cadence {
using namespace godot;
namespace {
bool number(const Variant &v, double &out) {
  if (v.get_type() != Variant::INT && v.get_type() != Variant::FLOAT) return false;
  out = double(v);
  return std::isfinite(out);
}
bool pair(const Variant &v, double &x, double &y) {
  if (v.get_type() != Variant::ARRAY) return false;
  const Array a = v;
  return a.size() == 2 && number(a[0], x) && number(a[1], y);
}
bool parse(const Dictionary &a, Door &door) {
  if (a.get("kind", "") != Variant("door") || a["motion"].get_type() != Variant::DICTIONARY) return false;
  const Dictionary m = a["motion"];
  const Variant kind = m.get("kind", ""), state = m.get("default_state", "");
  const bool sliding = kind == Variant("sliding"), single = kind == Variant("single_swing");
  if (!sliding && !single && kind != Variant("double_swing") && kind != Variant("unequal_double")) return false;
  if (state != Variant("open") && state != Variant("closed")) return false;
  door.default_open = state == Variant("open");
  double x, y, yaw, width = 0, thickness, height;
  if (!pair(a.get("center", {}), x, y) || !number(a.get("yaw", {}), yaw)
      || !number(a.get("width", {}), width) || width <= 0
      || !number(m.get("thickness", {}), thickness) || thickness <= 0
      || !number(m.get("height", {}), height) || height <= 0
      || !number(m.get("open_seconds", {}), door.open_seconds) || door.open_seconds <= 0
      || !number(m.get("close_seconds", {}), door.close_seconds) || door.close_seconds <= 0
      || m.get("leaves", {}).get_type() != Variant::ARRAY) return false;
  door.threshold = {x, y, width / 2, thickness / 2, std::cos(yaw), std::sin(yaw)};
  const Array leaves = m["leaves"];
  if (leaves.is_empty() || leaves.size() > 2 || (!sliding && leaves.size() != (single ? 1 : 2))) return false;
  for (int64_t i = 0; i < leaves.size(); ++i) {
    if (leaves[i].get_type() != Variant::DICTIONARY) return false;
    const Dictionary p = leaves[i];
    Leaf leaf{};
    leaf.thickness = thickness;
    leaf.height = height;
    if (!pair(p.get("hinge", {}), leaf.x, leaf.y) || !pair(p.get("slide_offset", {}), leaf.dx, leaf.dy)
        || !number(p.get("width", {}), leaf.width) || leaf.width <= 0 || leaf.width > width + CONTACT_TOLERANCE
        || !number(p.get("closed_yaw", {}), leaf.yaw) || !number(p.get("turn", {}), leaf.turn)
        || std::abs(leaf.turn) > 3.141594 || sliding != (leaf.turn == 0)
        || sliding != (leaf.dx != 0 || leaf.dy != 0)) return false;
    door.leaves.push_back(leaf);
  }
  return true;
}
}
void CadenceDoors::_bind_methods() {
  ClassDB::bind_method(D_METHOD("configure", "map"), &CadenceDoors::configure);
  ClassDB::bind_method(D_METHOD("fork"), &CadenceDoors::fork);
  ClassDB::bind_method(D_METHOD("command", "commands", "reset"), &CadenceDoors::command);
  ClassDB::bind_method(D_METHOD("observation"), &CadenceDoors::observation);
}
String CadenceDoors::configure(const Dictionary &map) {
  indices_ = Dictionary();
  ids.clear();
  doors.clear();
  // Godot's JSON reader uses floats for numbers; MessagePack preserves integers.
  double version = 0;
  if (!number(map.get("version", 1), version) || (version!=1 && version!=2)) return "Unknown map version";
  if (version==1) return "";
  if (map.get("annotations", {}).get_type() != Variant::ARRAY) return "Missing annotations";
  const Array annotations = map["annotations"];
  for (int64_t i = 0; i < annotations.size(); ++i) {
    if (annotations[i].get_type() != Variant::DICTIONARY) return "Invalid annotation";
    const Dictionary a = annotations[i];
    if (!a.has("motion")) continue;
    const Variant id = a.get("id", {});
    Door door{};
    if (id.get_type() != Variant::STRING || String(id).is_empty() || indices_.has(id) || !parse(a, door))
      return String("Invalid door motion: ") + String(id);
    indices_[id] = int64_t(doors.size());
    ids.push_back(String(id));
    doors.push_back(door);
  }
  return "";
}
Ref<CadenceDoors> CadenceDoors::fork() const {
  Ref<CadenceDoors> copy;
  copy.instantiate();
  copy->indices_ = indices_;
  copy->ids = ids;
  copy->doors = doors;
  return copy;
}
String CadenceDoors::command(const Dictionary &commands, bool reset) {
  const Array keys = commands.keys();
  for (int64_t i = 0; i < keys.size(); ++i) {
    const Variant key = keys[i], value = commands[key];
    if (!indices_.has(key)) return String("Unknown or leafless door: ") + String(key);
    if (value != Variant("open") && value != Variant(reset ? "closed" : "close"))
      return String("Invalid door command for ") + String(key);
  }
  for (size_t i = 0; i < doors.size(); ++i) {
    Door &door = doors[i];
    if (commands.has(ids[i])) door.target = commands[ids[i]] == Variant("open");
    else if (reset) door.target = door.default_open;
    if (reset) {
      door.fraction = door.target;
      door.blocked = false;
    }
  }
  return "";
}
bool CadenceDoors::advance(const PackedFloat64Array &robots, const PackedByteArray &active,
    const Disc &disc, const PedestrianSimulation &people, double dt, bool &opened) {
  struct Body { double x, y, radius; };
  std::vector<Body> bodies;
  bool changed = false;
  for (Door &door : doors) {
    door.blocked = false;
    if (door.fraction == double(door.target)) continue;
    if (bodies.empty()) {
      for (int64_t i = 0; i < active.size(); ++i) {
        if (!active[i]) continue;
        const double c = std::cos(robots[3*i+2]), s = std::sin(robots[3*i+2]);
        bodies.push_back({robots[3*i]+c*disc.center_x-s*disc.center_y,
          robots[3*i+1]+s*disc.center_x+c*disc.center_y, disc.radius});
      }
      for (const auto &p : people.agents) bodies.push_back({p.position.x, p.position.y, PEDESTRIAN_RADIUS});
      for (const auto &leg : people.legs()) {
        const Point p = leg_position(leg, 0, 0);
        bodies.push_back({p.x, p.y, LEG_RADIUS});
      }
    }
    double next = std::clamp(door.fraction + (door.target ? dt/door.open_seconds : -dt/door.close_seconds), 0.0, 1.0);
    if (std::abs(next-double(door.target)) < 1e-12) next = door.target;
    for (const Leaf &leaf : door.leaves) {
      if (std::any_of(bodies.begin(), bodies.end(), [&](const Body &b) {
        return leaf.obstructed(door.fraction, next, b.x, b.y, b.radius);
      })) {
        door.blocked = true;
        break;
      }
    }
    if (!door.blocked) {
      door.fraction = next;
      opened |= next == 1;
      changed = true;
    }
  }
  return changed;
}
std::vector<Box> CadenceDoors::obstacles() const {
  std::vector<Box> boxes;
  for (const Door &door : doors) {
    for (const Leaf &leaf : door.leaves) boxes.push_back(leaf.pose(door.fraction));
    if (door.fraction < 1) boxes.push_back(door.threshold);
  }
  return boxes;
}
Dictionary CadenceDoors::observation() const {
  Dictionary out;
  for (size_t i = 0; i < doors.size(); ++i) {
    const Door &d = doors[i];
    Dictionary row;
    row["state"] = d.target ? (d.fraction == 1 ? "open" : "opening") : (d.fraction == 0 ? "closed" : "closing");
    row["fraction"] = d.fraction;
    row["blocked"] = d.blocked;
    out[ids[i]] = row;
  }
  return out;
}
}
