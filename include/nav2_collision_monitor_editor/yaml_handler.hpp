#ifndef NAV2_COLLISION_MONITOR_EDITOR__YAML_HANDLER_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__YAML_HANDLER_HPP_
#include <filesystem>
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"


namespace nav2_collision_monitor_editor
{
Configuration loadYaml(const std::filesystem::path & path);
struct ExportOptions
{
  bool omit_defaults{false};
  bool clean_numbers{false};
  bool include_qos{true};
};
Configuration prepareExport(const Configuration & config, ExportOptions options);
Configuration changesOnlyExport(
  const Configuration & config, const Configuration & baseline, ExportOptions options,
  std::vector<std::string> * removed = nullptr);
// Existing files require explicit overwrite=true from a confirmed UI action.
void saveYaml(
  const Configuration & config, const std::filesystem::path & path,
  bool selected_only = false, bool overwrite = false, ExportOptions options = {});
std::vector<std::string> parameterDiff(const YAML::Node & live, const YAML::Node & draft);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__YAML_HANDLER_HPP_
