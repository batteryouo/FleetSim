#pragma once
#include <cstdint>
#include <string_view>

namespace cadence {
inline uint64_t splitmix64(uint64_t x) {
  x = (x ^ (x >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
  x = (x ^ (x >> 27)) * UINT64_C(0x94d049bb133111eb);
  return x ^ (x >> 31);
}
inline uint64_t fnv1a(std::string_view id) {
  uint64_t hash = UINT64_C(14695981039346656037);
  for (unsigned char c : id) hash = (hash ^ c) * UINT64_C(1099511628211);
  return hash;
}
inline double stream_uniform(uint64_t key, uint64_t &counter) {
  const uint64_t bits = splitmix64(key + (++counter) * UINT64_C(0x9e3779b97f4a7c15));
  return static_cast<double>(bits >> 11) * (1.0 / 9007199254740992.0);
}
}
