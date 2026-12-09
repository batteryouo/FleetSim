#pragma once

#include <fleetsim/core.hpp>
#include <msgpack.hpp>

namespace fleetsim::core::wire {

constexpr uint64_t version = 5;

Json request(std::string_view type);
void encode(const Json& value, msgpack::sbuffer& buffer);
Json to_json(const msgpack::object& value);
Result decode(std::string_view payload, std::string_view expected_type,
              msgpack::object_handle& reply);
void configured_robots(const msgpack::object& reply, const std::vector<std::string>& expected);
void observation(const msgpack::object& reply, const std::vector<std::string>& robots,
                 const Observation* previous, Observation& out);

}  // namespace fleetsim::core::wire
