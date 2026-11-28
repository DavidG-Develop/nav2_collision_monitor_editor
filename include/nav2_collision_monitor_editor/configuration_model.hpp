#ifndef NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_MODEL_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_MODEL_HPP_

#include <string>
#include <vector>

#include "yaml-cpp/yaml.h"


namespace nav2_collision_monitor_editor
{
enum class Distribution
{
  Jazzy,
  Lyrical,
  Rolling
};
struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};
using Polygon = std::vector<Point>;
struct Velocity
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};
using KeyPath = std::vector<std::string>;

YAML::Node parameter(const YAML::Node & node, const std::string & path);
void setParameter(YAML::Node node, const std::string & path, const YAML::Node & value);
std::vector<std::string> identifiers(const YAML::Node & node, const std::string & key);
std::string stringValue(
  const YAML::Node & node, const std::string & key,
  const std::string & fallback = "");
double numberValue(const YAML::Node & node, const std::string & key, double fallback = 0.0);
bool boolValue(const YAML::Node & node, const std::string & key, bool fallback = false);
Polygon readPoints(const YAML::Node & value);
YAML::Node writePoints(const Polygon & points);
YAML::Node doubleNode(double value);
std::string emitYaml(const YAML::Node & node);

// Deep-copy semantics are deliberate: YAML::Node normally shares mutable storage.
class Configuration
{
public:
  Configuration();
  Configuration(const Configuration & other);
  Configuration & operator=(const Configuration & other);
  static Configuration parse(const std::string & yaml);
  YAML::Node parameters() const;
  YAML::Node root() const
  {
    return root_;
  }
  const std::vector<KeyPath> & sections() const
  {
    return sections_;
  }
  const KeyPath & selected() const
  {
    return selected_;
  }
  void select(const KeyPath & path);
  std::string sectionName() const;
  std::string serialize(bool selected_only = false) const;
  Distribution target{Distribution::Jazzy};

private:
  YAML::Node root_;
  std::vector<KeyPath> sections_;
  KeyPath selected_;
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_MODEL_HPP_
