#include "codec.hpp"

#include <cstring>
#include <limits>
#include <stdexcept>

namespace fleetsim::core {

std::string_view status_name(Status status) noexcept {
  switch (status) {
    case Status::ok: return "ok";
    case Status::invalid_argument: return "invalid_argument";
    case Status::invalid_state: return "invalid_state";
    case Status::step_mismatch: return "step_mismatch";
    case Status::unsupported: return "unsupported";
    case Status::internal: return "internal";
    case Status::protocol_version: return "protocol_version";
    case Status::malformed: return "malformed";
    case Status::io: return "io";
    case Status::timeout: return "timeout";
    case Status::process: return "process";
    case Status::null_argument: return "null_argument";
  }
  return "internal";
}

std::string_view door_state_name(DoorState state) noexcept {
  switch (state) {
    case DoorState::closed: return "closed";
    case DoorState::opening: return "opening";
    case DoorState::open: return "open";
    case DoorState::closing: return "closing";
  }
  return {};
}

namespace wire {
namespace {

using Object = msgpack::object;
namespace type = msgpack::type;

uint32_t field_size(size_t size) {
  if (size > UINT32_MAX) {
    throw std::invalid_argument("MessagePack field exceeds the uint32 length limit");
  }
  return static_cast<uint32_t>(size);
}

using Packer = msgpack::packer<msgpack::sbuffer>;

void pack_string(Packer& packer, std::string_view value) {
  const auto size = field_size(value.size());
  packer.pack_str(size);
  packer.pack_str_body(value.data(), size);
}

void pack(Packer& packer, const Json& value) {
  switch (value.type()) {
    case Json::value_t::null: packer.pack_nil(); break;
    case Json::value_t::boolean: packer.pack(value.get<bool>()); break;
    case Json::value_t::number_integer: packer.pack_int64(value.get<int64_t>()); break;
    case Json::value_t::number_unsigned: packer.pack_uint64(value.get<uint64_t>()); break;
    case Json::value_t::number_float: packer.pack_double(value.get<double>()); break;
    case Json::value_t::string: pack_string(packer, value.get_ref<const std::string&>()); break;
    case Json::value_t::binary: {
      const auto& binary = value.get_binary();
      const auto size = field_size(binary.size());
      packer.pack_bin(size);
      if (size != 0) {
        packer.pack_bin_body(reinterpret_cast<const char*>(binary.data()), size);
      }
      break;
    }
    case Json::value_t::array:
      packer.pack_array(field_size(value.size()));
      for (const auto& item : value) {
        pack(packer, item);
      }
      break;
    case Json::value_t::object:
      packer.pack_map(field_size(value.size()));
      for (auto item = value.begin(); item != value.end(); ++item) {
        pack_string(packer, item.key());
        pack(packer, item.value());
      }
      break;
    default: throw std::invalid_argument("Unsupported MessagePack input");
  }
}

std::string_view string(const Object& value) {
  if (value.type != type::STR) {
    throw std::invalid_argument("Expected a string");
  }
  return {value.via.str.ptr, value.via.str.size};
}

const msgpack::object_map& map(const Object& value) {
  if (value.type != type::MAP) {
    throw std::invalid_argument("Expected a map");
  }
  return value.via.map;
}

const msgpack::object_array& array(const Object& value) {
  if (value.type != type::ARRAY) {
    throw std::invalid_argument("Expected an array");
  }
  return value.via.array;
}

const Object* find(const Object& value, std::string_view key) {
  const auto& entries = map(value);
  const Object* result = nullptr;
  for (uint32_t i = 0; i < entries.size; ++i) {
    if (string(entries.ptr[i].key) == key) {
      if (result) {
        throw std::invalid_argument("Duplicate field: " + std::string(key));
      }
      result = &entries.ptr[i].val;
    }
  }
  return result;
}

const Object& field(const Object& value, std::string_view key) {
  const auto* item = find(value, key);
  if (!item) {
    throw std::invalid_argument("Missing field: " + std::string(key));
  }
  return *item;
}

uint64_t unsigned_integer(const Object& value) {
  if (value.type != type::POSITIVE_INTEGER || value.via.u64 > INT64_MAX) {
    throw std::invalid_argument("Expected a nonnegative signed 64-bit integer");
  }
  return value.via.u64;
}

double number(const Object& value) {
  switch (value.type) {
    case type::FLOAT32:
    case type::FLOAT64: return value.via.f64;
    case type::POSITIVE_INTEGER: return static_cast<double>(unsigned_integer(value));
    case type::NEGATIVE_INTEGER: return static_cast<double>(value.via.i64);
    default: throw std::invalid_argument("Expected a float64 or signed 64-bit integer");
  }
}

bool boolean(const Object& value) {
  if (value.type != type::BOOLEAN) {
    throw std::invalid_argument("Expected a boolean");
  }
  return value.via.boolean;
}

template <size_t N>
std::array<double, N> vector(const Object& value) {
  const auto& elements = array(value);
  if (elements.size != N) {
    throw std::invalid_argument("Unexpected vector length");
  }
  std::array<double, N> result;
  for (size_t i = 0; i < N; ++i) {
    result[i] = number(elements.ptr[i]);
  }
  return result;
}

void fill_json(const Object& value, Json& out) {
  switch (value.type) {
    case type::NIL: out = nullptr; break;
    case type::BOOLEAN: out = value.via.boolean; break;
    case type::POSITIVE_INTEGER: out = unsigned_integer(value); break;
    case type::NEGATIVE_INTEGER: out = value.via.i64; break;
    case type::FLOAT32:
    case type::FLOAT64: out = value.via.f64; break;
    case type::STR: out = string(value); break;
    case type::BIN: {
      const auto* bytes = reinterpret_cast<const uint8_t*>(value.via.bin.ptr);
      out = value.via.bin.size == 0 ? Json::binary({}) :
        Json::binary({bytes, bytes + value.via.bin.size});
      break;
    }
    case type::ARRAY: {
      const auto& elements = array(value);
      if (!out.is_array()) {
        out = Json::array();
      }
      auto& items = out.get_ref<Json::array_t&>();
      items.resize(elements.size);
      for (uint32_t i = 0; i < elements.size; ++i) {
        fill_json(elements.ptr[i], items[i]);
      }
      break;
    }
    case type::MAP: {
      const auto& entries = map(value);
      out = Json::object();
      for (uint32_t i = 0; i < entries.size; ++i) {
        const auto key = string(entries.ptr[i].key);
        if (out.contains(key)) {
          throw std::invalid_argument("Duplicate event key");
        }
        fill_json(entries.ptr[i].val, out[key]);
      }
      break;
    }
    default: throw std::invalid_argument("Unsupported MessagePack value in event");
  }
}

void read_scan(const Object& value, Scan& scan) {
  scan.angle_min = number(field(value, "angle_min"));
  scan.angle_max = number(field(value, "angle_max"));
  scan.angle_increment = number(field(value, "angle_increment"));
  scan.range_min = number(field(value, "range_min"));
  scan.range_max = number(field(value, "range_max"));
  const auto& ranges = field(value, "ranges");
  static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
  if (ranges.type != type::BIN || ranges.via.bin.size % 8 != 0) {
    throw std::invalid_argument("ranges must be little-endian float64 values");
  }
  scan.ranges.resize(ranges.via.bin.size / 8);
  const auto* bytes = reinterpret_cast<const unsigned char*>(ranges.via.bin.ptr);
  for (double& range : scan.ranges) {
    uint64_t bits = 0;
    for (unsigned i = 0; i < 8; ++i) {
      bits |= static_cast<uint64_t>(*bytes++) << (8 * i);
    }
    std::memcpy(&range, &bits, sizeof(range));
  }
}

Status error_status(std::string_view code) {
  constexpr Status statuses[] = {Status::invalid_argument, Status::invalid_state,
    Status::step_mismatch, Status::unsupported, Status::internal,
    Status::protocol_version, Status::malformed};
  for (const auto status : statuses) {
    if (status_name(status) == code) {
      return status;
    }
  }
  return Status::internal;
}

DoorState door_state(std::string_view name) {
  constexpr DoorState states[] = {DoorState::closed, DoorState::opening, DoorState::open,
    DoorState::closing};
  for (const auto state : states) {
    if (door_state_name(state) == name) {
      return state;
    }
  }
  throw std::invalid_argument("Unrecognized door state");
}

template <typename Entry, typename Read>
void records(const Object& value, std::vector<Entry>& out, Read read) {
  const auto& entries = map(value);
  out.resize(entries.size);
  for (uint32_t i = 0; i < entries.size; ++i) {
    out[i].id.assign(string(entries.ptr[i].key));
    read(entries.ptr[i].val, out[i]);
  }
}

template <typename Entry, typename Read>
void optional_records(const Object& reply, std::string_view key,
                      std::optional<std::vector<Entry>>& out, Read read) {
  if (const auto* value = find(reply, key)) {
    if (!out) {
      out.emplace();
    }
    records(*value, *out, read);
  } else {
    out.reset();
  }
}
}  // namespace

Json request(std::string_view type_name) {
  return {{"protocol", version}, {"type", type_name}};
}

Json to_json(const msgpack::object& value) {
  Json out;
  fill_json(value, out);
  return out;
}

void encode(const Json& value, msgpack::sbuffer& buffer) {
  buffer.clear();
  Packer packer(buffer);
  pack(packer, value);
}

Result decode(std::string_view payload, std::string_view expected_type,
              msgpack::object_handle& reply) {
  try {
    size_t offset = 0;
    reply = msgpack::unpack(payload.data(), payload.size(), offset);
    if (offset != payload.size()) {
      return {Status::malformed, "Trailing data in World reply"};
    }
    if (reply.get().type != type::MAP) {
      return {Status::protocol_version, "Expected a protocol 5 reply"};
    }
    const auto* protocol = find(reply.get(), "protocol");
    if (!protocol || protocol->type != type::POSITIVE_INTEGER || protocol->via.u64 != version) {
      return {Status::protocol_version, "Expected a protocol 5 reply"};
    }
    const auto reply_type = string(field(reply.get(), "type"));
    if (reply_type == "error") {
      return {error_status(string(field(reply.get(), "code"))),
        std::string(string(field(reply.get(), "message")))};
    }
    if (reply_type != expected_type) {
      return {Status::malformed, "Unexpected World reply type: " + std::string(reply_type)};
    }
    return {};
  } catch (const std::exception& error) {
    return {Status::malformed, std::string("Undecodable reply: ") + error.what()};
  }
}

void configured_robots(const Object& reply, const std::vector<std::string>& expected) {
  const auto& robots = array(field(reply, "robots"));
  if (robots.size != expected.size()) {
    throw std::invalid_argument("Unexpected configured robot count");
  }
  for (uint32_t i = 0; i < robots.size; ++i) {
    if (string(robots.ptr[i]) != expected[i]) {
      throw std::invalid_argument("Unexpected configured robot ID");
    }
  }
}

void observation(const Object& reply, const std::vector<std::string>& robots,
                 const Observation* previous, Observation& out) {
  out.seed = unsigned_integer(field(reply, "seed"));
  out.step = unsigned_integer(field(reply, "step"));
  out.time = number(field(reply, "time"));
  const auto& entries = map(field(reply, "robots"));
  size_t index = 0;
  out.robots.resize(robots.size());
  for (size_t i = 0; i < robots.size(); ++i) {
    auto& robot = out.robots[i];
    if (previous && !previous->robots[i].active) {
      robot = previous->robots[i];
      robot.terminated_this_step = false;
      continue;
    }
    if (index == entries.size || string(entries.ptr[index].key) != robots[i]) {
      throw std::invalid_argument("Missing or out-of-order robot in World observation");
    }
    robot.id = robots[i];
    robot.has_sensed = false;
    const auto& value = entries.ptr[index++].val;
    robot.pose = vector<3>(field(value, "pose"));
    robot.velocity = vector<2>(field(value, "velocity"));
    robot.terminated_this_step = boolean(field(value, "terminated"));
    robot.active = !robot.terminated_this_step;
    read_scan(field(value, "scan"), robot.scan);
  }
  if (index != entries.size) {
    throw std::invalid_argument("Unexpected robot in World observation");
  }
  const auto& events = array(field(reply, "events"));
  out.events.resize(events.size);
  for (uint32_t i = 0; i < events.size; ++i) {
    map(events.ptr[i]);
    fill_json(events.ptr[i], out.events[i]);
  }
  optional_records(reply, "pedestrians", out.pedestrians, [](const Object& value, auto& pedestrian) {
    pedestrian.pose = vector<3>(field(value, "pose"));
    pedestrian.velocity = vector<2>(field(value, "velocity"));
    const auto& legs = array(field(value, "legs"));
    if (legs.size != pedestrian.legs.size()) {
      throw std::invalid_argument("Expected two pedestrian legs");
    }
    for (uint32_t i = 0; i < legs.size; ++i) {
      pedestrian.legs[i] = vector<2>(legs.ptr[i]);
    }
  });
  if (const auto* doors = find(reply, "doors")) {
    records(*doors, out.doors, [](const Object& value, auto& door) {
      door.state = door_state(string(field(value, "state")));
      door.fraction = number(field(value, "fraction"));
      door.blocked = boolean(field(value, "blocked"));
    });
  } else {
    out.doors.clear();
  }
  optional_records(reply, "obstacles", out.obstacles, [](const Object& value, auto& obstacle) {
    obstacle.type.assign(string(field(value, "type")));
    obstacle.pose = vector<3>(field(value, "pose"));
  });
}
}  // namespace wire
}  // namespace fleetsim::core
