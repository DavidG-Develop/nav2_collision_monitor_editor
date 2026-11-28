#ifndef NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_VALIDATOR_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_VALIDATOR_HPP_
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"
#include "nav2_collision_monitor_editor/velocity_polygon_evaluator.hpp"


namespace nav2_collision_monitor_editor
{
enum class Severity
{
  Error,
  Warning,
  Information
};
struct ValidationResult
{
  Severity severity;
  std::string path;
  std::string explanation;
  std::string suggestion;
};
std::vector<ValidationResult> validate(
  const Configuration & config,
  VelocityEnvelope envelope = {});
bool hasErrors(const std::vector<ValidationResult> & results);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__CONFIGURATION_VALIDATOR_HPP_
