#include "nav2_collision_monitor_editor/configuration_validator.hpp"

#include <algorithm>
#include <cmath>
#include <regex>
#include <set>

#include "nav2_collision_monitor_editor/compatibility.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"


namespace nav2_collision_monitor_editor
{
namespace
{
using Results = std::vector<ValidationResult>;
void issue(
  Results & results, Severity severity, const std::string & path,
  const std::string & text, const std::string & suggestion = "")
{
  results.push_back({severity, path, text, suggestion});
}
bool substitution(const YAML::Node & node)
{
  return node.IsScalar() && node.Scalar().find("$(") != std::string::npos;
}
bool isString(const YAML::Node & node)
{
  if (!node.IsScalar()) {return false;}
  if (node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str") {return true;}
  const auto text = node.Scalar();
  if (text == "true" || text == "false" || text == "True" || text == "False") {return false;}
  double number;
  return !YAML::convert<double>::decode(node, number);
}
void types(
  Results & results, const YAML::Node & node, const std::vector<Field> & fields,
  const std::string & prefix)
{
  for (const auto & f : fields) {
    auto v = parameter(node, f.key);
    if (!v) {
      continue;
    }
    auto path = prefix + f.key;
    if (substitution(v)) {
      issue(results, Severity::Warning, path, "Unresolved launch substitution is preserved",
            "Validate its resolved value in the launch environment");
      continue;
    }
    bool valid = v.IsScalar();
    try {
      switch (f.type) {
        case ParameterType::Strings:
          valid = v.IsSequence();
          if (valid) {
            for (const auto & item : v) {
              valid &= isString(item);
            }
          }
          break;
        case ParameterType::String:
          valid = isString(v);
          break;
        case ParameterType::Boolean:
          valid = valid && (v.Scalar() == "true" || v.Scalar() == "false") && v.Tag() != "!";
          break;
        case ParameterType::Integer:
          valid =
            valid && std::regex_match(v.Scalar(), std::regex("[-+]?[0-9]+")) && v.Tag() != "!";
          if (valid) {
            v.as<int64_t>();
          }
          break;
        case ParameterType::Double:
          valid = valid && v.Tag() != "!" && std::isfinite(v.as<double>()) &&
            v.Scalar().find_first_of(".eE") != std::string::npos;
          break;
      }
    } catch (...) {
      valid = false;
    }
    if (!valid) {
      issue(results, Severity::Error, path, "Invalid ROS parameter type or non-finite value",
            "Use the parameter's native ROS type (double values need a decimal point)");
    }
    if (f.type == ParameterType::Double && valid) {
      const auto n = v.as<double>();
      if ((f.key.find("timeout") != std::string::npos || f.key == "transform_tolerance" ||
        f.key == "min_range" || f.key == "linear_limit" || f.key == "angular_limit") &&
        n < 0)
      {
        issue(results, Severity::Error, path, "Value must be non-negative");
      }
      if ((f.key == "radius" || f.key == "simulation_time_step" ||
        f.key == "time_before_collision" || f.key == "sampling_distance" ||
        f.key == "obstacles_angle") &&
        n <= 0)
      {
        issue(results, Severity::Error, path, "Value must be strictly positive");
      }
      if (f.key == "slowdown_ratio" && (n < 0 || n > 1)) {
        issue(results, Severity::Error, path, "Slowdown ratio must be in [0, 1]");
      }
      if (f.key.find("direction_") == 0 && std::abs(n) > std::acos(-1.0)) {
        issue(results, Severity::Error, path, "Direction must be in [-pi, pi] radians");
      }
    }
    if (f.type == ParameterType::Integer && valid && f.key != "max_points" && v.as<int64_t>() < 1) {
      issue(results, Severity::Error, path,
            "Point and consecutive cycle thresholds must be >= 1");
    }
  }
}
void geometry(
  Results & results, const YAML::Node & value, const std::string & path,
  std::size_t minimum)
{
  if (substitution(value)) {
    return;
  }
  try {
    auto polygon = readPoints(value);
    for (const auto & error : geometryErrors(polygon)) {
      issue(results, Severity::Error, path, error);
    }
    if (polygon.size() < minimum) {
      issue(
          results, Severity::Error, path,
          "Audited Nav2 static parser requires at least " + std::to_string(minimum) + " vertices",
          "Add vertices; the editor does not silently repair geometry");
    }
  } catch (const std::exception & error) {
    issue(results, Severity::Error, path, error.what());
  }
}
std::vector<std::string> names(
  Results & results, const YAML::Node & node,
  const std::string & key, const std::string & prefix = "")
{
  std::vector<std::string> result;
  try {
    result = identifiers(node, key);
  } catch (const std::exception & e) {
    issue(results, Severity::Error, prefix + key, e.what());
    return {};
  }
  auto v = parameter(node, key);
  if (!v || !v.IsSequence() || result.empty()) {
    issue(results, Severity::Error, prefix + key, "A non-empty string array is required");
  }
  std::set<std::string> seen;
  for (const auto & name : result) {
    if (!std::regex_match(name, std::regex("[A-Za-z_][A-Za-z0-9_]*"))) {
      issue(results, Severity::Error, prefix + name, "Invalid identifier",
            "Use letters, digits and underscores, starting with a letter or underscore");
    }
    if (!seen.insert(name).second) {
      issue(results, Severity::Error, prefix + name, "Duplicate identifier");
    }
  }
  return result;
}
void unknown(
  Results & results, const YAML::Node & node, const std::vector<Field> & schema,
  const std::set<std::string> & children, const std::string & prefix,
  Distribution target)
{
  if (!node.IsMap()) {
    return;
  }
  std::set<std::string> known = children;
  for (const auto & f : schema) {
    known.insert(f.key);
  }
  known.insert("max_points");
  for (const auto & entry : node) {
    const auto key = entry.first.as<std::string>();
    if (known.count(key)) {
      continue;
    }
    bool unsupported =
      target == Distribution::Jazzy &&
      (key == "trigger_consecutive_points" || key == "release_consecutive_points" ||
      key == "transport_type" || key == "exclusion_zones" ||
      key == "collision_points_marker_3d" || key == "enabled");
    unsupported |= target != Distribution::Rolling && key == "transform_staleness_threshold";
    issue(results, unsupported ? Severity::Warning : Severity::Information, prefix + key,
          unsupported ? "Parameter is unsupported by the audited target; preserved" :
                        "Unknown or inapplicable parameter is preserved",
          "Review against the deployed Nav2 version");
  }
}
}  // namespace
std::vector<ValidationResult> validate(const Configuration & config, VelocityEnvelope envelope)
{
  Results results;
  try {
    const auto p = config.parameters();
    const auto nf = nodeFields(config.target);
    types(results, p, nf, "");
    const auto zones = names(results, p, "polygons");
    const auto sources = names(results, p, "observation_sources");
    std::set<std::string> children(zones.begin(), zones.end());
    for (const auto & source : sources) {
      if (!children.insert(source).second) {
        issue(results, Severity::Error, source, "Identifier is shared by zone and source");
      }
    }
    unknown(results, p, nf, children, "", config.target);
    if (stringValue(p, "cmd_vel_in_topic", "cmd_vel_smoothed") ==
      stringValue(p, "cmd_vel_out_topic", "cmd_vel"))
    {
      issue(results, Severity::Error, "cmd_vel_out_topic",
          "Velocity input and output form a feedback loop");
    }
    std::set<std::string> publication_topics;
    for (const auto & name : zones) {
      auto zone = parameter(p, name);
      auto prefix = name + ".";
      const auto type = stringValue(zone, "type");
      const auto action = stringValue(zone, "action_type");
      if (type != "polygon" && type != "circle" && type != "velocity_polygon") {
        issue(results, Severity::Error, prefix + "type", "Unsupported or missing zone type");
      }
      if (action != "stop" && action != "slowdown" && action != "limit" && action != "approach" &&
        action != "none")
      {
        issue(results, Severity::Error, prefix + "action_type",
            "Unsupported or missing action type");
      }
      auto fields = zoneFields(config.target, zone, name);
      types(results, zone, fields, prefix);
      std::vector<std::string> subnames;
      if (type == "velocity_polygon") {
        subnames = names(results, zone, "velocity_polygons", prefix);
        const bool holonomic = boolValue(zone, "holonomic");
        for (const auto & sub : subnames) {
          auto entry = parameter(zone, sub);
          auto subprefix = prefix + sub + ".";
          auto sf = subPolygonFields(holonomic);
          types(results, entry, sf, subprefix);
          for (const auto & key : {"linear_min", "linear_max", "theta_min", "theta_max",
              "points"})
          {
            if (!parameter(entry, key)) {
              issue(results, Severity::Error, subprefix + key, "Required parameter is missing");
            }
          }
          geometry(results, parameter(entry, "points"), subprefix + "points",
                 capabilities(config.target).minimum_static_vertices);
          for (const auto & base : {std::string("linear"), std::string("theta")}) {
            if (numberValue(entry, base + "_min") > numberValue(entry, base + "_max")) {
              issue(results, Severity::Error, subprefix + base + "_min", "Minimum exceeds maximum");
            }
          }
          if (holonomic && numberValue(entry, "linear_min") < 0) {
            issue(results, Severity::Warning, subprefix + "linear_min",
                "Negative magnitude range is partly unreachable");
          }
          unknown(results, entry, sf, {}, subprefix, config.target);
        }
        try {
          const auto coverage = analyzeCoverage(zone, envelope);
          if (coverage.uncovered) {
            issue(results, Severity::Warning, prefix + "velocity_polygons",
                "Expected velocity envelope contains uncovered combinations");
          }
          if (!coverage.stationary) {
            issue(results, Severity::Warning, prefix + "velocity_polygons",
                "Stationary velocity is uncovered");
          }
          if (!coverage.last_covers_envelope) {
            issue(results, Severity::Information, prefix + "velocity_polygons",
                "Last range is not an envelope-wide fallback");
          }
          if (coverage.overlapping) {
            issue(results, Severity::Information, prefix + "velocity_polygons",
                "Ranges overlap; ordered first match determines priority");
          }
          for (const auto & sub : coverage.shadowed) {
            issue(results, Severity::Warning, prefix + sub,
                "Range is shadowed throughout the expected envelope");
          }
          for (const auto & sub : coverage.unreachable) {
            issue(results, Severity::Warning, prefix + sub,
                "Range is unreachable within the expected envelope");
          }
        } catch (const std::exception & e) {
          issue(results, Severity::Warning, prefix, e.what());
        }
      } else if (type == "circle") {
        if (!parameter(zone, "radius") && stringValue(zone, "polygon_sub_topic").empty()) {
          issue(results, Severity::Error, prefix + "radius",
              "Static radius or dynamic radius topic is required");
        }
        if (action == "approach" && !parameter(zone, "radius")) {
          issue(results, Severity::Error, prefix + "radius",
              "Approach circle requires static radius; no footprint subscription exists");
        }
      } else if (type == "polygon") {
        if (parameter(zone, "points")) {
          geometry(results, parameter(zone, "points"), prefix + "points",
                 capabilities(config.target).minimum_static_vertices);
        } else if (action != "approach" && stringValue(zone, "polygon_sub_topic").empty()) {
          issue(results, Severity::Error, prefix + "points",
              "Static points or polygon_sub_topic is required");
        }
      }
      if (boolValue(zone, "visualize")) {
        auto topic = stringValue(zone, "polygon_pub_topic", name);
        if (topic.empty() || !publication_topics.insert(topic).second) {
          issue(results, Severity::Error, prefix + "polygon_pub_topic",
              "Visualization topic is empty or shared by multiple zones");
        }
        if (topic == stringValue(p, "cmd_vel_in_topic") ||
          topic == stringValue(p, "cmd_vel_out_topic"))
        {
          issue(results, Severity::Error, prefix + "polygon_pub_topic",
              "Polygon and velocity topics must differ");
        }
      }
      if (parameter(zone, "max_points")) {
        issue(results, Severity::Warning, prefix + "max_points",
            "Deprecated max_points overrides min_points with max_points+1");
      }
      for (const auto & source : identifiers(zone, "sources_names")) {
        if (std::find(sources.begin(), sources.end(), source) == sources.end()) {
          issue(results, Severity::Error, prefix + "sources_names",
              "Unknown observation source " + source);
        }
      }
      unknown(results, zone, fields, {subnames.begin(), subnames.end()}, prefix, config.target);
    }
    for (const auto & name : sources) {
      auto source = parameter(p, name);
      const auto sf = sourceFields(config.target, source);
      types(results, source, sf, name + ".");
      if (sourceMessageType(stringValue(source, "type", "scan")).empty()) {
        issue(results, Severity::Error, name + ".type", "Unsupported observation source type");
      }
      if (stringValue(source, "topic", "scan").empty()) {
        issue(results, Severity::Error, name + ".topic", "Source topic must not be empty");
      }
      if (numberValue(source, "min_height", 0.05) > numberValue(source, "max_height", 0.5)) {
        issue(results, Severity::Error, name + ".min_height",
            "Minimum height exceeds maximum height");
      }
      auto exclusions = identifiers(source, "exclusion_zones");
      unknown(results, source, sf, {exclusions.begin(), exclusions.end()}, name + ".",
            config.target);
    }
  } catch (const std::exception & error) {
    issue(results, Severity::Error, "ros__parameters", error.what(),
        "Correct the malformed parameter structure");
  }
  return results;
}
bool hasErrors(const std::vector<ValidationResult> & results)
{
  return std::any_of(results.begin(), results.end(),
           [](const auto & r) {return r.severity == Severity::Error;});
}
}  // namespace nav2_collision_monitor_editor
