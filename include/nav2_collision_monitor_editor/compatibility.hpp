#ifndef NAV2_COLLISION_MONITOR_EDITOR__COMPATIBILITY_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__COMPATIBILITY_HPP_
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"


namespace nav2_collision_monitor_editor
{
enum class ParameterType
{
  String,
  Boolean,
  Integer,
  Double,
  Strings
};
struct Field
{
  std::string key;
  ParameterType type;
  YAML::Node default_value;
  std::string description;
  bool runtime{false};
};
struct Capabilities
{
  bool retain_unmatched;
  bool consecutive_triggers;
  bool source_exclusions;
  std::size_t minimum_static_vertices;
};
Capabilities capabilities(Distribution target);
std::string distributionName(Distribution target);
std::vector<Field> nodeFields(Distribution target);
std::vector<Field> zoneFields(
  Distribution target, const YAML::Node & zone,
  const std::string & name);
std::vector<Field> subPolygonFields(bool holonomic);
std::vector<Field> sourceFields(Distribution target, const YAML::Node & source);
void applyDefaults(YAML::Node node, const std::vector<Field> & fields);
std::string sourceMessageType(const std::string & source_type);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__COMPATIBILITY_HPP_
