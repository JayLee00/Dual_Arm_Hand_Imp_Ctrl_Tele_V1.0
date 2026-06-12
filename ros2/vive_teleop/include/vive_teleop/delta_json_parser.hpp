#pragma once

#include <cctype>
#include <cstdio>
#include <string>

namespace vive_teleop {

inline size_t skipJsonWhitespace(const std::string& json, size_t pos) {
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {
    ++pos;
  }
  return pos;
}

// Match exact JSON key token (e.g. "pos": but not "abs_pos":).
inline size_t findJsonKey(const std::string& json, const char* key, size_t start = 0) {
  const std::string needle = std::string("\"") + key + "\"";
  for (size_t pos = json.find(needle, start); pos != std::string::npos;
       pos = json.find(needle, pos + 1)) {
    if (pos > 0 && (std::isalnum(static_cast<unsigned char>(json[pos - 1])) ||
                    json[pos - 1] == '_')) {
      continue;
    }
    size_t cursor = skipJsonWhitespace(json, pos + needle.size());
    if (cursor < json.size() && json[cursor] == ':') {
      return cursor + 1;
    }
  }
  return std::string::npos;
}

// Parses vive_teleop_delta JSON on /teleop/delta/{left,right}.
inline bool parseBoolAfterKey(const std::string& json, const char* key, bool& out) {
  const size_t value_pos = findJsonKey(json, key);
  if (value_pos == std::string::npos) {
    return false;
  }
  const size_t cursor = skipJsonWhitespace(json, value_pos);
  if (json.compare(cursor, 4, "true") == 0) {
    out = true;
    return true;
  }
  if (json.compare(cursor, 5, "false") == 0) {
    out = false;
    return true;
  }
  return false;
}

inline bool parseTripleAfterKey(const std::string& json, const char* key, double out[3]) {
  const size_t value_pos = findJsonKey(json, key);
  if (value_pos == std::string::npos) {
    return false;
  }
  const size_t bracket = skipJsonWhitespace(json, value_pos);
  if (bracket >= json.size() || json[bracket] != '[') {
    return false;
  }
  return std::sscanf(json.c_str() + bracket, "[%lf,%lf,%lf]", &out[0], &out[1], &out[2]) == 3 ||
         std::sscanf(json.c_str() + bracket, "[%lf, %lf, %lf]", &out[0], &out[1], &out[2]) == 3;
}

struct TeleopDeltaJson {
  double pos[3]{0.0, 0.0, 0.0};
  double rot[3]{0.0, 0.0, 0.0};
  bool engaged{false};
  bool valid{false};
  bool parsed{false};
};

inline TeleopDeltaJson parseTeleopDeltaJson(const std::string& json) {
  TeleopDeltaJson result;
  if (json.empty()) {
    return result;
  }

  const bool has_pos = parseTripleAfterKey(json, "pos", result.pos);
  const bool has_rot = parseTripleAfterKey(json, "rot", result.rot);
  const bool has_engaged = parseBoolAfterKey(json, "engaged", result.engaged);
  const bool has_valid = parseBoolAfterKey(json, "valid", result.valid);

  result.parsed = has_pos && has_rot && has_engaged && has_valid;
  return result;
}

}  // namespace vive_teleop
