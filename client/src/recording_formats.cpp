#include "recording_formats.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ryu/ryu.h>

namespace fleetsim::core::recording_detail {
namespace {

constexpr std::array<uint32_t, 64> constants = {
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};

uint32_t rotate(uint32_t word, unsigned bits) {
  return (word >> bits) | (word << (32 - bits));
}

void compress(const unsigned char* block, std::array<uint32_t, 8>& hash) {
  uint32_t words[64];
  for (unsigned i = 0; i < 16; ++i) {
    const auto* p = block + 4 * i;
    words[i] = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
  }
  for (unsigned i = 16; i < 64; ++i) {
    const auto x = words[i - 15], y = words[i - 2];
    const auto s0 = rotate(x, 7) ^ rotate(x, 18) ^ (x >> 3);
    const auto s1 = rotate(y, 17) ^ rotate(y, 19) ^ (y >> 10);
    words[i] = words[i - 16] + s0 + words[i - 7] + s1;
  }
  auto [a, b, c, d, e, f, g, h] = hash;
  for (unsigned i = 0; i < 64; ++i) {
    const auto s1 = rotate(e, 6) ^ rotate(e, 11) ^ rotate(e, 25);
    const auto choose = (e & f) ^ (~e & g);
    const auto t1 = h + s1 + choose + constants[i] + words[i];
    const auto s0 = rotate(a, 2) ^ rotate(a, 13) ^ rotate(a, 22);
    const auto majority = (a & b) ^ (a & c) ^ (b & c);
    h = g;
    g = f;
    f = e;
    e = d + t1;
    d = c;
    c = b;
    b = a;
    a = t1 + s0 + majority;
  }
  const std::array state{a, b, c, d, e, f, g, h};
  for (size_t i = 0; i < state.size(); ++i) hash[i] += state[i];
}

void float_text(double value, std::string& out) {
  if (!std::isfinite(value)) {
    out += std::isnan(value) ? "NaN" : std::signbit(value) ? "-Infinity" : "Infinity";
    return;
  }
  if (std::signbit(value)) out += '-';
  if (value == 0) {
    out += "0.0";
    return;
  }
  char buffer[32];
  const int length = d2s_buffered_n(std::abs(value), buffer);
  const auto e = std::find(buffer, buffer + length, 'E');
  const int exponent = std::stoi(std::string(e + 1, buffer + length));
  if (exponent < -4 || exponent >= 16) {
    out.append(buffer, e);
    out += exponent < 0 ? "e-" : "e+";
    if (std::abs(exponent) < 10) out += '0';
    out += std::to_string(std::abs(exponent));
    return;
  }
  std::string digits(buffer, e);
  digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
  const int point = exponent + 1;
  if (point <= 0) {
    out += "0.";
    out.append(static_cast<size_t>(-point), '0');
    out += digits;
  } else if (static_cast<size_t>(point) >= digits.size()) {
    out += digits;
    out.append(static_cast<size_t>(point) - digits.size(), '0');
    out += ".0";
  } else {
    out.append(digits, 0, point);
    out += '.';
    out.append(digits, point);
  }
}

void string_text(const Json& value, std::string& out) {
  for (const auto c : value.dump(-1, ' ', true)) {
    if (c == '\x7f') out += "\\u007f";
    else out += c;
  }
}

void indent(unsigned depth, std::string& out) {
  out += '\n';
  out.append(2 * depth, ' ');
}

void json_text(const Json& value, unsigned depth, std::string& out) {
  if (value.is_number_float()) {
    float_text(value.get<double>(), out);
  } else if (value.is_string()) {
    string_text(value, out);
  } else if (value.is_array() || value.is_object()) {
    const bool object = value.is_object();
    out += object ? '{' : '[';
    for (auto item = value.begin(); item != value.end(); ++item) {
      if (item != value.begin()) out += ',';
      indent(depth + 1, out);
      if (object) {
        string_text(Json(item.key()), out);
        out += ": ";
      }
      json_text(item.value(), depth + 1, out);
    }
    if (!value.empty()) indent(depth, out);
    out += object ? '}' : ']';
  } else {
    out += value.dump();
  }
}
}  // namespace

std::string sha256(std::string_view bytes) {
  // SHA-256 compression, padding and digest order from FIPS 180-4.
  std::array<uint32_t, 8> hash = {
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
  };
  const uint64_t bits = uint64_t(bytes.size()) * 8;
  while (bytes.size() >= 64) {
    compress(reinterpret_cast<const unsigned char*>(bytes.data()), hash);
    bytes.remove_prefix(64);
  }
  unsigned char tail[128]{};
  if (!bytes.empty()) std::memcpy(tail, bytes.data(), bytes.size());
  tail[bytes.size()] = 0x80;
  const size_t end = bytes.size() < 56 ? 64 : 128;
  for (unsigned i = 0; i < 8; ++i) tail[end - 1 - i] = static_cast<unsigned char>(bits >> (8 * i));
  compress(tail, hash);
  if (end == 128) compress(tail + 64, hash);
  const char hex[] = "0123456789abcdef";
  std::string result;
  result.reserve(64);
  for (const auto word : hash) {
    for (int shift = 28; shift >= 0; shift -= 4) result += hex[(word >> shift) & 0xf];
  }
  return result;
}

std::string index_json(const Json& index) {
  std::string out;
  json_text(index, 0, out);
  out += '\n';
  return out;
}
}  // namespace fleetsim::core::recording_detail
