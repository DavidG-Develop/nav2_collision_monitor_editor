#include "nav2_collision_monitor_editor/yaml_handler.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <algorithm>
#include <fstream>
#include <cmath>
#include <iomanip>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>

#include "nav2_collision_monitor_editor/compatibility.hpp"


namespace nav2_collision_monitor_editor
{
Configuration loadYaml(const std::filesystem::path & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open " + path.string());
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return Configuration::parse(buffer.str());
}
namespace
{
bool isString(const YAML::Node & node)
{
  return node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str";
}
bool matchesDefault(const YAML::Node & value, const Field & field)
{
  if (!value || !field.default_value) {return false;}
  if (field.type != ParameterType::String && isString(value)) {return false;}
  try {
    switch (field.type) {
      case ParameterType::Double:
        return value.IsScalar() && value.Scalar().find_first_of(".eE") != std::string::npos &&
               value.as<double>() == field.default_value.as<double>();
      case ParameterType::Integer:
        return value.IsScalar() && value.as<int64_t>() == field.default_value.as<int64_t>();
      case ParameterType::Boolean:
        return value.IsScalar() && value.as<bool>() == field.default_value.as<bool>();
      case ParameterType::String:
        return value.IsScalar() && value.Scalar() == field.default_value.Scalar();
      case ParameterType::Strings:
        return value.IsSequence() && value.as<std::vector<std::string>>() ==
               field.default_value.as<std::vector<std::string>>();
    }
  } catch (...) {
  }
  return false;
}
std::string cleanDouble(double value)
{
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(12) << value;
  return stream.str();
}
void prepareFields(YAML::Node node, const std::vector<Field> & fields, ExportOptions options)
{
  if (!node.IsMap()) {return;}
  for (const auto & field : fields) {
    const auto value = parameter(node, field.key);
    if (!value) {continue;}
    if (options.omit_defaults && matchesDefault(value, field)) {
      node.remove(field.key);
      continue;
    }
    if (options.clean_numbers && field.type == ParameterType::Double && value.IsScalar() &&
      !isString(value) && value.Scalar().find_first_of(".eE") != std::string::npos)
    {
      try {
        const auto number = value.as<double>();
        if (!std::isfinite(number)) {continue;}
        auto text = cleanDouble(number);
        if (text.find_first_of(".eE") == std::string::npos) {text += ".0";}
        setParameter(node, field.key, YAML::Load(text));
      } catch (...) {
      }
    }
  }
  const bool has_points = std::any_of(fields.begin(), fields.end(),
      [](const Field & field) {return field.key == "points";});
  if (options.clean_numbers && has_points && parameter(node, "points")) {
    try {
      const auto points = readPoints(parameter(node, "points"));
      std::ostringstream stream;
      stream.imbue(std::locale::classic());
      stream << '[';
      for (std::size_t i = 0; i < points.size(); ++i) {
        if (i) {stream << ", ";}
        stream << '[' << cleanDouble(points[i].x) << ", " << cleanDouble(points[i].y) << ']';
      }
      stream << ']';
      setParameter(node, "points", YAML::Node(stream.str()));
    } catch (...) {
    }
  }
}
}  // namespace
Configuration prepareExport(const Configuration & config, ExportOptions options)
{
  Configuration result = config;
  if (!options.omit_defaults && !options.clean_numbers && options.include_qos) {return result;}
  auto names = [](const YAML::Node & node, const std::string & key) {
      try {
        return identifiers(node, key);
      } catch (...) {
        return std::vector<std::string>{};
      }
    };
  auto p = result.parameters();
  if (!options.include_qos) {p.remove("qos_overrides");}
  const auto sources = names(p, "observation_sources");
  for (const auto & name : names(p, "polygons")) {
    auto node = parameter(p, name);
    const auto fields = zoneFields(config.target, node, name);
    if (options.omit_defaults && parameter(node, "sources_names").IsSequence() &&
      parameter(p, "observation_sources").IsSequence() && names(node, "sources_names") == sources)
    {
      node.remove("sources_names");
    }
    if (stringValue(node, "type") == "velocity_polygon") {
      for (const auto & sub : names(node, "velocity_polygons")) {
        prepareFields(parameter(node, sub), subPolygonFields(boolValue(node, "holonomic")),
            options);
      }
    }
    prepareFields(node, fields, options);
  }
  for (const auto & name : sources) {
    auto node = parameter(p, name);
    prepareFields(node, sourceFields(config.target, node), options);
  }
  prepareFields(p, nodeFields(config.target), options);
  return result;
}
namespace
{
YAML::Node changedParameters(
  const YAML::Node & before, const YAML::Node & current, const YAML::Node & formatted,
  const std::string & path, std::vector<std::string> & removed)
{
  YAML::Node changes(YAML::NodeType::Map);
  for (const auto & entry : current) {
    const auto key = entry.first.as<std::string>();
    const auto previous = parameter(before, key);
    const auto value = entry.second;
    if (previous && emitYaml(previous) == emitYaml(value)) {continue;}
    if (previous.IsMap() && value.IsMap()) {
      auto nested = changedParameters(previous, value, parameter(formatted, key),
        path.empty() ? key : path + "." + key, removed);
      if (nested.size()) {changes[key] = nested;}
    } else {
      changes[key] = YAML::Clone(parameter(formatted, key));
    }
  }
  if (before.IsMap()) {
    for (const auto & entry : before) {
      const auto key = entry.first.as<std::string>();
      if (!parameter(current, key)) {removed.push_back(path.empty() ? key : path + "." + key);}
    }
  }
  return changes;
}
}  // namespace
Configuration changesOnlyExport(
  const Configuration & config, const Configuration & baseline, ExportOptions options,
  std::vector<std::string> * removed)
{
  auto reference = baseline;
  YAML::Node before(YAML::NodeType::Map);
  for (const auto & section : reference.sections()) {
    if (section == config.selected()) {
      reference.select(section);
      before.reset(YAML::Clone(reference.parameters()));
      break;
    }
  }
  auto current = YAML::Clone(config.parameters());
  if (!options.include_qos) {before.remove("qos_overrides"); current.remove("qos_overrides");}
  // Changes back to a default value must remain explicit in an override file.
  auto formatted = prepareExport(config, {false, options.clean_numbers, options.include_qos});
  std::vector<std::string> deletions;
  auto changes = changedParameters(before, current, formatted.parameters(), "", deletions);
  Configuration result = config;
  auto p = result.parameters();
  p = YAML::Clone(changes);
  if (removed) {*removed = std::move(deletions);}
  return result;
}
void saveYaml(
  const Configuration & config, const std::filesystem::path & path,
  bool selected_only, bool overwrite, ExportOptions options)
{
  std::string pattern = path.string() + ".tmp.XXXXXX";
  std::vector<char> temporary(pattern.begin(), pattern.end());
  temporary.push_back('\0');
  int fd = mkstemp(temporary.data());
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "Creating temporary YAML");
  }
  try {
    const auto text = prepareExport(config, options).serialize(selected_only) + "\n";
    std::size_t written = 0;
    while (written < text.size()) {
      auto count = write(fd, text.data() + written, text.size() - written);
      if (count < 0 && errno == EINTR) {
        continue;
      }
      if (count <= 0) {
        throw std::system_error(errno, std::generic_category(), "Writing YAML");
      }
      written += count;
    }
    if (fsync(fd) != 0) {
      throw std::system_error(errno, std::generic_category(), "Syncing YAML");
    }
    close(fd);
    fd = -1;
    // link is atomic and fails with EEXIST; avoids a check-then-rename overwrite race.
    if (overwrite) {
      if (rename(temporary.data(), path.c_str()) != 0) {
        throw std::system_error(errno, std::generic_category(), "Replacing YAML");
      }
    } else {
      if (link(temporary.data(), path.c_str()) != 0) {
        throw std::system_error(errno, std::generic_category(), "Saving YAML without overwrite");
      }
      unlink(temporary.data());
    }
  } catch (...) {
    if (fd >= 0) {
      close(fd);
    }
    unlink(temporary.data());
    throw;
  }
}
namespace
{
void flatten(
  const YAML::Node & node, const std::string & prefix,
  std::map<std::string, std::string> & values, int depth = 0)
{
  if (depth > 64) {
    throw std::runtime_error("Parameter tree exceeds 64 levels");
  }
  if (!node.IsMap()) {
    values[prefix] = emitYaml(node);
    return;
  }
  for (const auto & entry : node) {
    auto key = entry.first.as<std::string>();
    flatten(entry.second, prefix.empty() ? key : prefix + "." + key, values, depth + 1);
  }
}
}  // namespace
std::vector<std::string> parameterDiff(const YAML::Node & live, const YAML::Node & draft)
{
  std::map<std::string, std::string> left, right;
  flatten(live, "", left);
  flatten(draft, "", right);
  std::set<std::string> keys;
  for (const auto & entry : left) {
    keys.insert(entry.first);
  }
  for (const auto & entry : right) {
    keys.insert(entry.first);
  }
  std::vector<std::string> result;
  for (const auto & key : keys) {
    const auto a = left.find(key), b = right.find(key);
    const auto av = a != left.end() ? a->second : "<absent>";
    const auto bv = b != right.end() ? b->second : "<absent>";
    if (av != bv) {
      result.push_back(key + ": live=" + av + " → draft=" + bv);
    }
  }
  return result;
}
}  // namespace nav2_collision_monitor_editor
