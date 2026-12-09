#pragma once

#include <fleetsim/core.hpp>

namespace fleetsim::core::recording_detail {
bool hides(const Json& configure, const char* field);
Json observed_configure(const Json& configure);
}  // namespace fleetsim::core::recording_detail
