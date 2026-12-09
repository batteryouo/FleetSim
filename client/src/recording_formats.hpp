#pragma once

#include <fleetsim/core.hpp>

namespace fleetsim::core::recording_detail {
std::string sha256(std::string_view bytes);
std::string index_json(const Json& index);
}  // namespace fleetsim::core::recording_detail
