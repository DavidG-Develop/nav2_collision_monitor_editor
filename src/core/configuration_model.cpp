#include "nav2_collision_monitor_editor/configuration_model.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <set>
#include <stdexcept>


namespace nav2_collision_monitor_editor
{
namespace
{
void inspectYaml(const YAML::Node & node, std::vector<YAML::Node> & ancestors, std::size_t & count)
{
  if (++count > 100000 || ancestors.size() > 64) {
    throw std::runtime_error("YAML exceeds the supported size/depth limit");
  }
  for (const auto & ancestor : ancestors) {
    if (node.is(ancestor)) {throw std::runtime_error("Cyclic YAML aliases are unsupported");}
  }
  if (!node.IsMap() && !node.IsSequence()) {return;}
  ancestors.push_back(node);
  std::set<std::string> keys;
  if (node.IsMap()) {
    for (const auto & entry : node) {
      if (!entry.first.IsScalar()) {throw std::runtime_error("YAML map keys must be scalar");}
      const auto key = entry.first.Scalar();
      if (key == "<<") {
        throw std::runtime_error("YAML merge keys are unsupported; expand them before import");
      }
      if (!keys.insert(key).second) {throw std::runtime_error("Duplicate YAML key: " + key);}
      inspectYaml(entry.second, ancestors, count);
    }
  } else {
    for (const auto & item : node) {
      inspectYaml(item, ancestors, count);
    }
  }
  ancestors.pop_back();
}
void emitNode(YAML::Emitter & emitter, const YAML::Node & node, int depth)
{
  if (depth > 64) {throw std::runtime_error("YAML nesting or cyclic alias exceeds 64 levels");}
  if (node.IsMap()) {
    emitter << YAML::BeginMap;
    for (const auto & entry : node) {
      emitter << YAML::Key;
      emitNode(emitter, entry.first, depth + 1);
      emitter << YAML::Value;
      emitNode(emitter, entry.second, depth + 1);
    }
    emitter << YAML::EndMap;
  } else if (node.IsSequence()) {
    emitter << YAML::BeginSeq;
    for (const auto & item : node) {
      emitNode(emitter, item, depth + 1);
    }
    emitter << YAML::EndSeq;
  } else if (node.IsScalar() && (node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str")) {
    // yaml-cpp's default node emitter drops quoted-scalar style and can change ROS types.
    emitter << YAML::DoubleQuoted << node.Scalar() << YAML::Auto;
  } else {emitter << node;}
}
void findSections(const YAML::Node & node, KeyPath path, std::vector<KeyPath> & result)
{
  if (path.size() > 64) {
    throw std::runtime_error("YAML nesting exceeds 64 levels");
  }
  if (!node.IsMap()) {
    return;
  }
  for (const auto & entry : node) {
    if (!entry.first.IsScalar()) {
      throw std::runtime_error("YAML map keys must be scalar");
    }
    auto child = path;
    child.push_back(entry.first.as<std::string>());
    if (child.back() == "ros__parameters") {
      if (!entry.second.IsMap()) {
        throw std::runtime_error("ros__parameters must be a map");
      }
      result.push_back(child);
    } else {
      findSections(entry.second, child, result);
    }
  }
}
YAML::Node at(const YAML::Node & root, const KeyPath & path)
{
  YAML::Node cursor = root;
  for (const auto & key : path) {
    if (!cursor.IsMap()) {
      return YAML::Node(YAML::NodeType::Undefined);
    }
    cursor.reset(static_cast<const YAML::Node &>(cursor)[key]);
  }
  return cursor;
}
YAML::Node expandDotted(const YAML::Node & source)
{
  if (!source.IsMap()) {return YAML::Clone(source);}
  YAML::Node output(YAML::NodeType::Map);
  for (const auto & entry : source) {
    const auto key = entry.first.as<std::string>();
    if (key.find('.') == std::string::npos) {output[key] = expandDotted(entry.second);}
  }
  for (const auto & entry : source) {
    const auto key = entry.first.as<std::string>();
    if (key.find('.') == std::string::npos) {continue;}
    if (parameter(output, key)) {
      throw std::runtime_error("Ambiguous nested and dotted parameter: " + key);
    }
    setParameter(output, key, expandDotted(entry.second));
  }
  return output;
}
}  // namespace

YAML::Node parameter(const YAML::Node & node, const std::string & path)
{
  if (!node || !node.IsMap()) {
    return YAML::Node(YAML::NodeType::Undefined);
  }
  if (node[path]) {
    return node[path];
  }
  const auto dot = path.find('.');
  if (dot == std::string::npos) {
    return YAML::Node(YAML::NodeType::Undefined);
  }
  return parameter(node[path.substr(0, dot)], path.substr(dot + 1));
}

void setParameter(YAML::Node node, const std::string & path, const YAML::Node & value)
{
  const auto dot = path.find('.');
  if (static_cast<const YAML::Node &>(node)[path] || dot == std::string::npos) {
    node[path] = YAML::Clone(value);
  } else {
    auto child = node[path.substr(0, dot)];
    if (!child || child.IsNull()) {
      node[path.substr(0, dot)] = YAML::Node(YAML::NodeType::Map);
    }
    setParameter(node[path.substr(0, dot)], path.substr(dot + 1), value);
  }
}

std::vector<std::string> identifiers(const YAML::Node & node, const std::string & key)
{
  auto value = parameter(node, key);
  if (!value || !value.IsSequence()) {
    return {};
  }
  return value.as<std::vector<std::string>>();
}
std::string stringValue(
  const YAML::Node & node, const std::string & key,
  const std::string & fallback)
{
  auto value = parameter(node, key);
  return value && value.IsScalar() ? value.as<std::string>() : fallback;
}
double numberValue(const YAML::Node & node, const std::string & key, double fallback)
{
  try {
    auto v = parameter(node, key);
    return v ? v.as<double>() : fallback;
  } catch (...) {
    return fallback;
  }
}
bool boolValue(const YAML::Node & node, const std::string & key, bool fallback)
{
  try {
    auto v = parameter(node, key);
    return v ? v.as<bool>() : fallback;
  } catch (...) {
    return fallback;
  }
}
Polygon readPoints(const YAML::Node & value)
{
  if (!value) {
    return {};
  }
  const auto pairs = value.IsScalar() ? YAML::Load(value.as<std::string>()) : value;
  if (!pairs.IsSequence()) {
    throw std::runtime_error("Expected a sequence of [x, y] pairs");
  }
  Polygon result;
  for (const auto & pair : pairs) {
    if (!pair.IsSequence() || pair.size() != 2) {
      throw std::runtime_error("Each vertex must contain exactly two coordinates");
    }
    result.push_back({pair[0].as<double>(), pair[1].as<double>()});
  }
  return result;
}
YAML::Node writePoints(const Polygon & points)
{
  std::ostringstream text;
  text << std::setprecision(17) << '[';
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (i) {
      text << ", ";
    }
    text << '[' << points[i].x << ", " << points[i].y << ']';
  }
  text << ']';
  return YAML::Node(text.str());
}
YAML::Node doubleNode(double value)
{
  if (std::isnan(value)) {return YAML::Load(".nan");}
  if (std::isinf(value)) {return YAML::Load(value < 0 ? "-.inf" : ".inf");}
  std::ostringstream stream;
  stream << std::setprecision(17) << value;
  auto text = stream.str();
  if (text.find_first_of(".eE") == std::string::npos) {text += ".0";}
  return YAML::Load(text);
}
Configuration::Configuration()
: root_(YAML::Load("collision_monitor:\n  ros__parameters:\n    polygons: []\n    "
    "observation_sources: []\n")),
  sections_({{"collision_monitor", "ros__parameters"}}),
  selected_(sections_.front())
{
}

Configuration::Configuration(const Configuration & other)
: target(other.target),
  root_(YAML::Clone(other.root_)),
  sections_(other.sections_),
  selected_(other.selected_)
{
}

Configuration & Configuration::operator=(const Configuration & other)
{
  if (this != &other) {
    target = other.target;
    root_.reset(YAML::Clone(other.root_));
    sections_ = other.sections_;
    selected_ = other.selected_;
  }
  return *this;
}
Configuration Configuration::parse(const std::string & yaml)
{
  Configuration config;
  auto documents = YAML::LoadAll(yaml);
  if (documents.size() != 1) {
    throw std::runtime_error("Exactly one ROS YAML document is supported");
  }
  config.root_.reset(documents.front());
  std::vector<YAML::Node> ancestors;
  std::size_t node_count = 0;
  inspectYaml(config.root_, ancestors, node_count);
  config.sections_.clear();
  if (!config.root_.IsMap()) {
    throw std::runtime_error("ROS parameter YAML must be a map");
  }
  findSections(config.root_, {}, config.sections_);
  if (config.sections_.empty()) {
    throw std::runtime_error("No ros__parameters sections found");
  }
  config.selected_ = config.sections_.front();
  for (const auto & section : config.sections_) {
    if (parameter(at(config.root_, section), "polygons")) {
      auto parameters = at(config.root_, section);
      parameters = expandDotted(parameters);
      config.selected_ = section;
    }
  }
  for (const auto & section : config.sections_) {
    if (parameter(at(config.root_, section), "polygons")) {config.selected_ = section; break;}
  }
  return config;
}
YAML::Node Configuration::parameters() const
{
  return at(root_, selected_);
}
void Configuration::select(const KeyPath & path)
{
  if (std::find(sections_.begin(), sections_.end(), path) == sections_.end()) {
    throw std::runtime_error("Unknown ROS parameter section");
  }
  selected_ = path;
}
std::string Configuration::sectionName() const
{
  std::string name;
  for (std::size_t i = 0; i + 1 < selected_.size(); ++i) {
    name += name.empty() && selected_[i].find('/') == 0 ? selected_[i] : "/" + selected_[i];
  }
  return name;
}
std::string Configuration::serialize(bool selected_only) const
{
  if (!selected_only) {return emitYaml(root_);}
  YAML::Node output(YAML::NodeType::Map);
  YAML::Node cursor = output;
  for (std::size_t i = 0; i + 1 < selected_.size(); ++i) {
    cursor[selected_[i]] = YAML::Node(YAML::NodeType::Map);
    cursor.reset(cursor[selected_[i]]);
  }
  cursor["ros__parameters"] = YAML::Clone(parameters());
  return emitYaml(output);
}
std::string emitYaml(const YAML::Node & node)
{
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(17);
  emitNode(emitter, node, 0);
  if (!emitter.good()) {throw std::runtime_error(emitter.GetLastError());}
  return emitter.c_str();
}
}  // namespace nav2_collision_monitor_editor
