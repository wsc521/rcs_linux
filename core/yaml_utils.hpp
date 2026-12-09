#pragma once

#include <yaml-cpp/yaml.h>

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <string>

namespace rcs::yaml_util {

inline std::string to_upper_ascii(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  }
  return s;
}

inline bool load_yaml_file(const std::string& path, YAML::Node& root, std::string& err) {
  namespace fs = std::filesystem;
  std::error_code ec;
  if (!fs::exists(path, ec)) {
    err = "Config file not found: " + path;
    return false;
  }
  if (fs::is_directory(path, ec)) {
    err = "Expected YAML file but found directory: " + path;
    return false;
  }
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& ex) {
    err = "Failed to parse YAML file '" + path + "': " + ex.what();
    return false;
  }
  if (!root.IsDefined() || root.IsNull() || !root.IsMap()) {
    err = "YAML root in '" + path + "' must be a mapping";
    return false;
  }
  return true;
}

inline bool require_map(const YAML::Node& parent,
                        const char* key,
                        const std::string& ctx,
                        YAML::Node& out,
                        std::string& err) {
  if (!parent.IsMap()) {
    err = ctx + ": expected a YAML mapping";
    return false;
  }
  const YAML::Node candidate = parent[key];
  if (!candidate.IsDefined() || candidate.IsNull() || !candidate.IsMap()) {
    err = ctx + ": missing or invalid mapping '" + key + "'";
    return false;
  }
  out.reset(candidate);
  return true;
}

inline bool require_seq(const YAML::Node& parent,
                        const char* key,
                        const std::string& ctx,
                        YAML::Node& out,
                        std::string& err) {
  if (!parent.IsMap()) {
    err = ctx + ": expected a YAML mapping";
    return false;
  }
  const YAML::Node candidate = parent[key];
  if (!candidate.IsDefined() || candidate.IsNull() || !candidate.IsSequence()) {
    err = ctx + ": missing or invalid sequence '" + key + "'";
    return false;
  }
  out.reset(candidate);
  return true;
}

inline bool parse_i64_scalar(const YAML::Node& node,
                             const std::string& field,
                             int64_t& out,
                             std::string& err) {
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar integer field '" + field + "'";
    return false;
  }
  const std::string s = node.Scalar();
  if (s.empty()) {
    err = "Empty integer field '" + field + "'";
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long long val = std::strtoll(s.c_str(), &end, 0);
  if (errno == ERANGE || end == s.c_str() || *end != '\0') {
    err = "Invalid integer value '" + s + "' for field '" + field + "'";
    return false;
  }
  out = static_cast<int64_t>(val);
  return true;
}

template <typename TargetInt>
inline bool parse_ranged_int(const YAML::Node& parent,
                             const char* key,
                             const std::string& ctx,
                             int64_t min_val,
                             int64_t max_val,
                             TargetInt& out,
                             std::string& err) {
  const YAML::Node node = parent[key];
  int64_t val = 0;
  if (!parse_i64_scalar(node, ctx + "." + key, val, err)) {
    return false;
  }
  if (val < min_val || val > max_val) {
    err = "Out-of-range integer for '" + ctx + "." + key + "': " + std::to_string(val) +
          " (expected [" + std::to_string(min_val) + ", " + std::to_string(max_val) + "])";
    return false;
  }
  out = static_cast<TargetInt>(val);
  return true;
}

inline bool parse_finite_double(const YAML::Node& parent,
                                const char* key,
                                const std::string& ctx,
                                double& out,
                                std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar floating-point field '" + field + "'";
    return false;
  }
  const std::string s = node.Scalar();
  if (s.empty()) {
    err = "Empty floating-point field '" + field + "'";
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const double val = std::strtod(s.c_str(), &end);
  if (errno == ERANGE || end == s.c_str() || *end != '\0' || !std::isfinite(val)) {
    err = "Invalid or non-finite floating-point value '" + s + "' for field '" + field + "'";
    return false;
  }
  out = val;
  return true;
}

inline bool parse_bool_field(const YAML::Node& parent,
                             const char* key,
                             const std::string& ctx,
                             bool& out,
                             std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar boolean field '" + field + "'";
    return false;
  }
  try {
    out = node.as<bool>();
  } catch (const YAML::Exception&) {
    err = "Invalid boolean value '" + node.Scalar() + "' for field '" + field + "'";
    return false;
  }
  return true;
}

inline bool parse_nonempty_string(const YAML::Node& parent,
                                  const char* key,
                                  const std::string& ctx,
                                  std::string& out,
                                  std::string& err) {
  const std::string field = ctx + "." + key;
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    err = "Missing or non-scalar string field '" + field + "'";
    return false;
  }
  out = node.Scalar();
  if (out.empty()) {
    err = "Empty string not allowed for field '" + field + "'";
    return false;
  }
  return true;
}

}  // namespace rcs::yaml_util
