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

// Decimal numbers below are stored least significant digit first, without leading zeros.
void trim(std::string& digits) {
  while (digits.size() > 1 && digits.back() == '0') digits.pop_back();
}

void add(std::string& digits, const std::string& number) {
  unsigned carry = 0;
  for (size_t i = 0; i < number.size() || carry != 0; ++i) {
    unsigned sum = carry + (i < number.size() ? unsigned(number[i] - '0') : 0);
    if (i < digits.size()) {
      sum += unsigned(digits[i] - '0');
      digits[i] = char('0' + sum % 10);
    } else {
      digits += char('0' + sum % 10);
    }
    carry = sum / 10;
  }
}

bool less(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) return a.size() < b.size();
  return std::lexicographical_compare(a.rbegin(), a.rend(), b.rbegin(), b.rend());
}

// a - b for a >= b.
std::string subtract(std::string a, const std::string& b) {
  int borrow = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    int digit = (a[i] - '0') - borrow - (i < b.size() ? b[i] - '0' : 0);
    borrow = digit < 0;
    a[i] = char('0' + digit + 10 * borrow);
  }
  trim(a);
  return a;
}

std::string_view strip(std::string_view text) {
  constexpr const char* space = " \t\n\r\f\v";
  const auto first = text.find_first_not_of(space);
  if (first == std::string_view::npos) return {};
  return text.substr(first, text.find_last_not_of(space) - first + 1);
}

// Python's int(text, base): surrounding whitespace, an optional sign, the base's optional prefix, then digits.
void python_int(std::string_view text, unsigned base, bool& negative, std::string& digits) {
  text = strip(text);
  negative = !text.empty() && text.front() == '-';
  if (!text.empty() && (negative || text.front() == '+')) text.remove_prefix(1);
  if (text.size() > 1 && text[0] == '0') {
    const char prefix = char(text[1] | 0x20);
    if ((base == 16 && prefix == 'x') || (base == 8 && prefix == 'o') || (base == 2 && prefix == 'b')) {
      text.remove_prefix(2);
    }
  }
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  digits = "0";
  for (const char c : text) {
    const unsigned digit = c >= '0' && c <= '9' ? unsigned(c - '0') :
      c >= 'a' && c <= 'f' ? unsigned(c - 'a' + 10) :
      c >= 'A' && c <= 'F' ? unsigned(c - 'A' + 10) : 99;
    if (digit >= base) throw std::invalid_argument("Invalid YAML integer");
    accumulate(digits, base, digit);
  }
}

// PyYAML's construct_yaml_int: underscores removed, then a sign, then 0b, 0x, a leading 0 (octal), sexagesimal
// or decimal, in that order. Each part goes through Python's int(), so sexagesimal components may have any
// size, whitespace or a sign: 1:75 is 135 and 1:-5 is 55.
Json yaml_integer(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  if (text.empty()) throw std::invalid_argument("Invalid YAML integer");
  // Positive and negative parts are summed apart, then subtracted.
  std::string positive("0"), negatives("0"), digits;
  bool minus = false;
  const auto part = [&](std::string_view value, unsigned base) {
    python_int(value, base, minus, digits);
    add(minus ? negatives : positive, digits);
  };
  if (text.rfind("0b", 0) == 0) {
    part(std::string_view(text).substr(2), 2);
  } else if (text.rfind("0x", 0) == 0) {
    part(std::string_view(text).substr(2), 16);
  } else if (text.front() == '0') {
    part(text, 8);
  } else if (text.find(':') != std::string::npos) {
    size_t start = 0;
    for (;;) {
      const auto end = text.find(':', start);
      accumulate(positive, 60, 0);
      accumulate(negatives, 60, 0);
      part(std::string_view(text).substr(start, end == std::string::npos ? end : end - start), 10);
      if (end == std::string::npos) break;
      start = end + 1;
    }
  } else {
    part(text, 10);
  }
  trim(positive);
  trim(negatives);
  if (less(positive, negatives)) negative = !negative;
  digits = less(positive, negatives) ? subtract(negatives, positive) : subtract(positive, negatives);
  if (negative && digits != "0") digits += '-';
  std::reverse(digits.begin(), digits.end());
  try {
    return Json::parse(digits);
  } catch (const Json::out_of_range&) {
    // Beyond the double range; callers' finite checks report the field.
    return negative ? -infinity : infinity;
  }
}

// A decimal float whose syntax is valid but whose extraction failed is out of range. As Python's float() does,
// overflow gives an infinity, which callers' finite checks report with the field, and underflow gives zero.
double beyond_range(const std::string& text) {
  const bool negative = text.front() == '-';
  const auto e = text.find_first_of("eE");
  long long magnitude = 0;
  if (e != std::string::npos) {
    size_t i = e + 1;
    const bool down = text[i] == '-';
    if (text[i] == '+' || text[i] == '-') ++i;
    for (; i < text.size(); ++i) magnitude = std::min(magnitude * 10 + (text[i] - '0'), 1LL << 40);
    if (down) magnitude = -magnitude;
  }
  const auto mantissa = text.substr(0, e);
  const auto first = mantissa.find_first_of("123456789");
  const auto point = std::min(mantissa.find('.'), mantissa.size());
  if (first != std::string::npos) {
    // The power of ten of the first significant digit: 123 gives 2 and 0.001 gives -3.
    magnitude += first < point ? static_cast<long long>(point - first) - 1 : -static_cast<long long>(first - point);
  }
  const double out = first != std::string::npos && magnitude > 0 ? infinity : 0.0;
  return negative ? -out : out;
}

// Python's float(text) for the forms YAML allows: surrounding whitespace, then inf, infinity or nan with an
// optional sign, or a decimal number.
double python_float(std::string_view value) {
  std::string text(strip(value));
  const auto lower = [](std::string word) {
    for (auto& c : word) c = char(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
    return word;
  };
  const bool sign = !text.empty() && (text.front() == '-' || text.front() == '+');
  const auto word = lower(text.substr(sign ? 1 : 0));
  if (word == "inf" || word == "infinity") return text.front() == '-' ? -infinity : infinity;
  if (word == "nan") return std::numeric_limits<double>::quiet_NaN();
  static const std::regex decimal(R"(^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$)");
  if (!std::regex_match(text, decimal)) throw std::invalid_argument("Invalid YAML float");
  std::istringstream input(text);
  input.imbue(std::locale::classic());
  double out = 0;
  if (!(input >> out)) return beyond_range(text);
  return out;
}

// PyYAML's construct_yaml_float: underscores removed, lower case, a sign, then .inf, .nan, sexagesimal or a
// plain float, each part through Python's float().
double yaml_float(std::string text) {
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());
  for (auto& c : text) c = char(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
  if (text.empty()) throw std::invalid_argument("Invalid YAML float");
  const bool negative = text.front() == '-';
  if (negative || text.front() == '+') text.erase(0, 1);
  double out = 0;
  if (text == ".inf") {
    out = infinity;
  } else if (text == ".nan") {
    return std::numeric_limits<double>::quiet_NaN();
  } else if (text.find(':') == std::string::npos) {
    out = python_float(text);
  } else {
    double factor = 1;
    // The reference expands sexagesimal components from least significant to most significant.
    for (;;) {
      const auto end = text.rfind(':');
      out += factor * python_float(std::string_view(text).substr(end == std::string::npos ? 0 : end + 1));
      if (end == std::string::npos) break;
      text.resize(end);
      factor *= 60;
    }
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
  if (tag == "?" && text == "<<") throw std::invalid_argument("YAML merge keys (<<) are not supported");
  if (tag != "?" || std::regex_search(text, timestamp) || text == "=") {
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
