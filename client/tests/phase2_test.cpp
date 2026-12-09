#include "codec.hpp"
#include "noise.hpp"
#include "recording_formats.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {
using namespace fleetsim::core;

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

uint64_t bits(double value) {
  uint64_t out;
  std::memcpy(&out, &value, sizeof(out));
  return out;
}

void streams() {
  using namespace noise_detail;
  struct Vector {
    const char* text;
    uint64_t seed, step, index, hash, word, draw;
  };
  // Python env.noise stream vectors include the counter wraparound and UTF-8 hash input.
  const Vector inputs[] = {
    {"r0/lidar_range", 0, 0, 4, 0xcdf4325efe874478ULL, 0x59a71d8613b4d5ffULL, 0x3fd669c76184ed34ULL},
    {"A100_02/odometry", 7, 37, 1, 0x839155654ac35038ULL, 0x2bb57424581bb1f6ULL, 0x3fc5daba122c0dd8ULL},
    {u8"caf\u00e9/odometry_bias", INT64_MAX, INT64_MAX, UINT32_MAX,
     0x6802ecccf9513defULL, 0xafcca483c78cdc25ULL, 0x3fe5f9949078f19bULL},
    {"z/lidar_dropout", 2026, 4, 399, 0xab472b08c29ce4d4ULL, 0x1e1cc4036d3e103fULL, 0x3fbe1cc4036d3e10ULL}
  };
  check(mix64(0) == 0 && mix64(0x9e3779b97f4a7c15ULL) == 0xe220a8397b1dcdafULL, "SplitMix64");
  for (const auto& v : inputs) {
    const auto hash = fnv1a(v.text);
    const auto word = stream_word(v.seed ^ hash, v.step, v.index);
    check(hash == v.hash, "FNV-1a");
    check(word == v.word, "SplitMix64 counter");
    check(bits(uniform(word)) == v.draw, "53-bit uniform");
  }
}

void quantization() {
  using namespace noise_detail;
  struct Vector {
    double range, resolution, minimum, maximum;
    uint64_t expected;
  };
  // Expected bits from numpy.rint followed by the Python REP-117 comparisons.
  const Vector inputs[] = {
    {0.25, 0.5, -1., 2., 0x0000000000000000ULL},
    {0.75, 0.5, -1., 2., 0x3ff0000000000000ULL},
    {1.25, 0.5, -1., 2., 0x3ff0000000000000ULL},
    {1.75, 0.5, -1., 2., 0x4000000000000000ULL},
    {-0.25, 0.5, -1., 2., 0x8000000000000000ULL},
    {-0.75, 0.5, -1., 2., 0xbff0000000000000ULL},
    {5., 1e-320, 0.1, 10., 0x4014000000000000ULL},
    {0.49, 0.25, 0.5, 2., 0x3fe0000000000000ULL},
    {0.24, 0.25, 0.5, 2., 0xfff0000000000000ULL},
    {2.01, 0.5, 0.5, 2., 0x4000000000000000ULL},
    {2.26, 0.5, 0.5, 2., 0x7ff0000000000000ULL},
    {0.5, 0., 0.5, 2., 0x3fe0000000000000ULL},
    {2., 0., 0.5, 2., 0x4000000000000000ULL},
    {0x1.fffffffffffffp-2, 0., 0.5, 2., 0xfff0000000000000ULL},
    {std::numeric_limits<double>::infinity(), 0., 0.5, 2., 0x7ff0000000000000ULL}
  };
  for (const auto& v : inputs) {
    check(bits(lidar_postprocess(v.range, v.resolution, v.minimum, v.maximum)) == v.expected,
      "Lidar quantization/clamping bits");
  }
  check(bits(normalize_yaw(-0x1.921fb54442d18p+1)) == 0x400921fb54442d18ULL &&
    bits(normalize_yaw(-0x1.921fb54442d18p+2)) == 0x8000000000000000ULL, "Yaw wrap bits");
}

void rejected(const std::function<void()>& parse, const char* message) {
  try {
    parse();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error(message);
}

void validation() {
  constexpr const char* yaml = R"(provisional: [lidar.resolution]
version: 0x1
odometry:
  rotation_stddev_per_radian: 0.0
  translation_stddev_per_meter: 0
  angular_scale_stddev: .0
  linear_scale_stddev: +0.0
  translation_stddev_per_radian: 0.0e+0
  rotation_stddev_per_meter: 0
lidar:
  dropout_probability: .1
  resolution: 1.0e-2
  range_stddev_per_meter: 0.0
  range_stddev: 0
)";
  const auto parse = [](std::string_view source) {
    std::istringstream input{std::string(source)};
    return parse_noise_yaml(input);
  };
  const auto spec = parse(yaml);
  check(spec.dump() ==
    R"({"version":1,"lidar":{"range_stddev":0.0,"range_stddev_per_meter":0.0,"resolution":0.01,"dropout_probability":0.1},"odometry":{"linear_scale_stddev":0.0,"angular_scale_stddev":0.0,"translation_stddev_per_meter":0.0,"translation_stddev_per_radian":0.0,"rotation_stddev_per_meter":0.0,"rotation_stddev_per_radian":0.0},"provisional":["lidar.resolution"]})",
    "Canonical YAML field order or types");
  rejected([&] { parse(std::string(yaml) + "version: 1\n"); }, "Duplicate YAML key accepted");
  rejected([&] { parse("1: hello\n"); }, "Non-string YAML key accepted");
  rejected([&] {
    auto input = std::string(yaml);
    input.replace(input.find("1.0e-2"), 6, "1e-2");
    parse(input);
  }, "YAML 1.1 string accepted as a number");

  auto bad = spec;
  bad["lidar"].erase("resolution");
  rejected([&] { validate_noise(bad); }, "Missing field accepted");
  bad = spec;
  bad["odometry"]["other"] = 1;
  rejected([&] { validate_noise(bad); }, "Unknown field accepted");
  bad = spec;
  bad["lidar"]["dropout_probability"] = 1;
  rejected([&] { validate_noise(bad); }, "Invalid probability accepted");
  bad = spec;
  bad["odometry"]["linear_scale_stddev"] = -0.02;
  rejected([&] { validate_noise(bad); }, "Negative standard deviation accepted");
  bad = spec;
  bad["version"] = 1.0;
  rejected([&] { validate_noise(bad); }, "Float version accepted");
  bad = spec;
  bad["provisional"].push_back("lidar.resolution");
  rejected([&] { validate_noise(bad); }, "Duplicate provisional path accepted");
  bad["provisional"][1] = "lidar.resolution.unknown";
  rejected([&] { validate_noise(bad); }, "Unknown provisional path accepted");
}

void formats() {
  using namespace recording_detail;
  check(sha256("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "Empty SHA-256");
  check(sha256("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA-256 of abc");
  check(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
    "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1", "SHA-256 extra padding block");
  check(sha256(std::string(1000000, 'a')) ==
    "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0", "SHA-256 multi-block");

  const auto document = Json::parse(
    R"({"f":[0.0,-0.0,1.0,1e-5,1e-4,1e15,1e16,1e23,1.2345678901234567,5e-324,1e-308,2.2250738585072014e-308],"s":"quote \" \\ \u00e9 \ud83d\ude00 \u007f\n","a":[],"b":{}})");
  const auto encoded = index_json(document);
  check(encoded == R"({
  "f": [
    0.0,
    -0.0,
    1.0,
    1e-05,
    0.0001,
    1000000000000000.0,
    1e+16,
    1e+23,
    1.2345678901234567,
    5e-324,
    1e-308,
    2.2250738585072014e-308
  ],
  "s": "quote \" \\ \u00e9 \ud83d\ude00 \u007f\n",
  "a": [],
  "b": {}
}
)", encoded.c_str());

  constexpr char raw[] = "\x83\xa1" "z\xca\x3f\x80\0\0" "\xa1" "n\xd1\0\x01" "\xa1" "b\xc4\x01\xff";
  auto input = msgpack::unpack(raw, sizeof(raw) - 1);
  msgpack::sbuffer output;
  wire::encode(wire::to_json(input.get()), output);
  constexpr char expected[] = "\x83\xa1" "z\xcb\x3f\xf0\0\0\0\0\0\0" "\xa1" "n\x01" "\xa1" "b\xc4\x01\xff";
  check(std::string_view(output.data(), output.size()) == std::string_view(expected, sizeof(expected) - 1),
    "Recording re-encoding coerced a type or changed map order");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string_view mode = argc > 1 ? argv[1] : "";
    if (mode == "streams") streams();
    else if (mode == "quantization") quantization();
    else if (mode == "validation") validation();
    else if (mode == "formats") formats();
    else return 2;
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
