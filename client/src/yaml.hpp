#pragma once

#include <fleetsim/core.hpp>
#include <iosfwd>
#include <string_view>

namespace fleetsim::core {

// One YAML document as JSON, resolved with the YAML 1.1 core rules that PyYAML safe_load applies.
// Anchors and aliases are expanded. Merge keys (<<), timestamps, non-string keys, duplicate keys and other
// unsupported scalars throw std::invalid_argument naming `what`; read errors throw std::ios_base::failure.
// .inf, .nan and integers beyond the double range come back as non-finite numbers, which JSON text cannot hold:
// callers check them and name the field.
Json parse_yaml(std::istream& input, std::string_view what);
Json load_yaml_file(const std::filesystem::path& path, std::string_view what);

}  // namespace fleetsim::core
