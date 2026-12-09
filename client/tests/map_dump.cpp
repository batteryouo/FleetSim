#include <fleetsim/fleetsim.hpp>

#include <nlohmann/json.hpp>

#include <fstream>
#include <iostream>

namespace {
using Json = nlohmann::ordered_json;
using Kind = fleetsim::AnnotationKind;

Json text(std::optional<std::string_view> value) {
  return value ? Json(std::string(*value)) : Json(nullptr);
}

Json pair(const std::array<double, 2>& value) {
  return Json::array({value[0], value[1]});
}

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

// Writes every view of a map. Finders must return the views of the indexed items.
Json dump(const fleetsim::Map& map) {
  Json result{{"id", std::string(map.id())}, {"version", map.version()}};
  auto& annotations = result["annotations"] = Json::array();
  for (size_t i = 0; i < map.annotation_count(Kind::all); ++i) {
    const auto item = map.annotation(Kind::all, i);
    require(map.find(std::string(item.id())).json().data() == item.json().data(), "find disagrees with the index");
    annotations.push_back({{"id", std::string(item.id())}, {"kind", static_cast<int32_t>(item.kind())},
      {"label", text(item.label())}, {"room", text(item.room())}, {"center", pair(item.center())},
      {"size", pair(item.size())}, {"yaw", item.yaw()}, {"width", item.width()},
      {"has_nav_point", item.has_nav_point()}, {"nav_point", pair(item.nav_point())},
      {"has_motion", item.has_motion()}, {"json", std::string(item.json())}});
  }
  auto& kinds = result["kinds"] = Json::object();
  for (const auto kind : {Kind::point, Kind::door, Kind::zone, Kind::other}) {
    auto& ids = kinds[std::to_string(static_cast<int32_t>(kind))] = Json::array();
    for (size_t i = 0; i < map.annotation_count(kind); ++i) ids.push_back(std::string(map.annotation(kind, i).id()));
  }
  auto& primitives = result["primitives"] = Json::array();
  for (size_t i = 0; i < map.primitive_count(); ++i) {
    const auto item = map.primitive(i);
    require(map.find_primitive(std::string(item.id())).json().data() == item.json().data(),
      "find_primitive disagrees with the index");
    primitives.push_back({{"id", std::string(item.id())}, {"center", pair(item.center())},
      {"size", pair(item.size())}, {"yaw", item.yaw()}, {"z_min", item.z_min()}, {"z_max", item.z_max()},
      {"kind", text(item.kind())}, {"lidar_transparent", item.lidar_transparent()},
      {"json", std::string(item.json())}});
  }
  return result;
}
}  // namespace

// Usage: fleetsim_map_dump OUTPUT [MAP...] [--world GODOT SPEC MAP...]
// Writes {"maps": [...], "world": [...]}: each MAP through Map::load, then World::map() after
// configuring one World with each map after --world, with one robot.
int main(int argc, char** argv) {
  if (argc < 2) return 2;
  try {
    Json output{{"maps", Json::array()}, {"world", Json::array()}};
    int i = 2;
    for (; i < argc && std::string_view(argv[i]) != "--world"; ++i) {
      output["maps"].push_back(dump(fleetsim::Map::load(argv[i])));
    }
    if (i < argc) {
      if (argc - i < 3) return 2;
      fsim_launch_options options{};
      options.struct_size = sizeof(options);
      options.godot_path = argv[i + 1];
      auto world = fleetsim::World::launch(&options);
      for (int j = i + 3; j < argc; ++j) {
        world.configure(fleetsim::Config::from_files(argv[j], argv[i + 2], {}, {"r"}));
        output["world"].push_back(dump(world.map()));
      }
      world.close();
    }
    std::ofstream file(argv[1], std::ios::binary);
    file << output.dump() << '\n';
    return file ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
