#include "yaml.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

namespace fleetsim::core {
namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();

// Accumulate in decimal so YAML integers outside uint64 are rounded only once.
void accumulate(std::string& digits, unsigned base, unsigned value) {
  for (auto& digit : digits) {
    value += base * unsigned(digit - '0');
    digit = char('0' + value % 10);
    value /= 10;
  }
  while (value != 0) {
    digits += char('0' + value % 10);
    value /= 10;
  }
}

Json yaml_integer(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  const bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  std::string digits("0");
  if (text.find(':') != std::string::npos) {
    size_t start = 0;
    do {
      const auto end = text.find(':', start);
      const auto component = text.substr(start, end - start);
      if (component.empty()) throw std::invalid_argument("Invalid YAML integer");
      if (start == 0) {
        for (const char digit : component) {
          if (digit < '0' || digit > '9') throw std::invalid_argument("Invalid YAML integer");
          accumulate(digits, 10, unsigned(digit - '0'));
        }
      } else {
        size_t consumed = 0;
        const auto number = std::stoul(component, &consumed);
        if (consumed != component.size() || number >= 60) {
          throw std::invalid_argument("Invalid YAML integer");
        }
        accumulate(digits, 60, static_cast<unsigned>(number));
      }
      if (end == std::string::npos) break;
      start = end + 1;
    } while (true);
  } else {
    unsigned base = 10;
    size_t start = 0;
    if (text.size() > 1 && text.front() == '0') {
      base = 8;
      if (text[1] == 'x' || text[1] == 'b') {
        base = text[1] == 'x' ? 16 : 2;
        start = 2;
      }
    }
    if (start == text.size()) throw std::invalid_argument("Invalid YAML integer");
    for (size_t i = start; i < text.size(); ++i) {
      const char c = text[i];
      unsigned digit = c >= '0' && c <= '9' ? unsigned(c - '0') :
        c >= 'a' && c <= 'f' ? unsigned(c - 'a' + 10) :
        c >= 'A' && c <= 'F' ? unsigned(c - 'A' + 10) : 99;
      if (digit >= base) throw std::invalid_argument("Invalid YAML integer");
      accumulate(digits, base, digit);
    }
  }
  if (negative && digits != "0") digits += '-';
  std::reverse(digits.begin(), digits.end());
  return Json::parse(digits);
}

double yaml_float(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  std::string lower = text;
  for (auto& c : lower) {
    if (c >= 'A' && c <= 'Z') c = char(c - 'A' + 'a');
  }
  if (lower == ".inf" || lower == "+.inf") return infinity;
  if (lower == "-.inf") return -infinity;
  if (lower == ".nan") return std::numeric_limits<double>::quiet_NaN();
  static const std::regex decimal(R"(^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$)");
  const auto parse = [&](std::string component) {
    if (!std::regex_match(component, decimal)) throw std::invalid_argument("Invalid YAML float");
    std::istringstream input(component);
    input.imbue(std::locale::classic());
    double out = 0;
    if (!(input >> out)) throw std::invalid_argument("Invalid YAML float");
    return out;
  };
  if (text.find(':') == std::string::npos) return parse(text);
  const bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  double out = 0;
  double factor = 1;
  // The reference expands sexagesimal components from least significant to most significant.
  for (;;) {
    const auto end = text.rfind(':');
    out += factor * parse(text.substr(end == std::string::npos ? 0 : end + 1));
    if (end == std::string::npos) break;
    text.resize(end);
    factor *= 60;
  }
  return negative ? -out : out;
}

Json yaml_value(const YAML::Node& node, unsigned depth = 0) {
  if (depth > 16) throw std::invalid_argument("Invalid nested YAML");
  if (node.IsNull()) return nullptr;
  const auto tag = node.Tag();
  if (node.IsMap() && (tag == "?" || tag == "tag:yaml.org,2002:map")) {
    Json values = Json::object();
    for (const auto& row : node) {
      const auto key = yaml_value(row.first, depth + 1);
      if (!key.is_string()) throw std::invalid_argument("YAML mapping keys must be strings");
      const auto& name = key.get_ref<const std::string&>();
      if (values.contains(name)) throw std::invalid_argument("Duplicate YAML key: " + name);
      values[name] = yaml_value(row.second, depth + 1);
    }
    return values;
  }
  if (node.IsSequence() && (tag == "?" || tag == "tag:yaml.org,2002:seq")) {
    Json values = Json::array();
    for (const auto& value : node) values.push_back(yaml_value(value, depth + 1));
    return values;
  }
  if (!node.IsScalar()) throw std::invalid_argument("Unsupported YAML value");
  const auto text = node.Scalar();
  if (tag == "!" || tag == "tag:yaml.org,2002:str") return text;
  static const std::regex integer(
    R"(^[+-]?(?:0b[0-1_]+|0[0-7_]+|0|[1-9][0-9_]*|0x[0-9a-fA-F_]+|[1-9][0-9_]*(?::[0-5]?[0-9])+)$)");
  static const std::regex floating(
    R"(^[-+]?(?:[0-9][0-9_]*\.[0-9_]*(?:[eE][-+][0-9]+)?|[0-9][0-9_]*(?::[0-5]?[0-9])+\.[0-9_]*|\.(?:inf|Inf|INF))$|^\.[0-9][0-9_]*(?:[eE][-+][0-9]+)?$|^\.(?:nan|NaN|NAN)$)");
  static const std::regex boolean(R"(^(?:yes|Yes|YES|no|No|NO|true|True|TRUE|false|False|FALSE|on|On|ON|off|Off|OFF)$)");
  static const std::regex timestamp(R"(^[0-9]{4}-[0-9]{1,2}-[0-9]{1,2}(?:$|[Tt \t]))");
  if (tag == "tag:yaml.org,2002:int" || (tag == "?" && std::regex_match(text, integer))) {
    return yaml_integer(text);
  }
  if (tag == "tag:yaml.org,2002:float" || (tag == "?" && std::regex_match(text, floating))) {
    return yaml_float(text);
  }
  if (tag == "tag:yaml.org,2002:bool" || (tag == "?" && std::regex_match(text, boolean))) {
    if (!std::regex_match(text, boolean) && tag != "?") {
      throw std::invalid_argument("Invalid YAML boolean");
    }
    return text[0] == 'y' || text[0] == 'Y' || text[0] == 't' || text[0] == 'T' ||
      ((text[0] == 'o' || text[0] == 'O') && text.size() == 2);
  }
  if (tag == "tag:yaml.org,2002:null") return nullptr;
  if (tag != "?" || std::regex_search(text, timestamp) || text == "<<" || text == "=") {
    throw std::invalid_argument("Unsupported YAML scalar");
  }
  return text;
}
}  // namespace

Json parse_yaml(std::istream& input, std::string_view what) {
  const std::string name(what);
  try {
    const auto docs = YAML::LoadAll(input);
    if (input.bad()) throw std::ios_base::failure("Cannot read " + name + " YAML");
    if (docs.size() != 1) throw std::invalid_argument("Expected one " + name + " YAML document");
    return yaml_value(docs.front());
  } catch (const YAML::Exception& error) {
    throw std::invalid_argument("Invalid " + name + " YAML: " + error.what());
  }
}

Json load_yaml_file(const std::filesystem::path& path, std::string_view what) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::ios_base::failure("Cannot read " + path.u8string());
  return parse_yaml(file, what);
}

}  // namespace fleetsim::core
