#ifndef NAV2_COLLISION_MONITOR_EDITOR__VELOCITY_POLYGON_EVALUATOR_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__VELOCITY_POLYGON_EVALUATOR_HPP_
#include <optional>
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"


namespace nav2_collision_monitor_editor
{
struct VelocitySelection
{
  std::vector<std::string> matches;
  std::optional<std::string> selected;
  bool retained{false};
  double speed{0};
  double direction{0};
};
struct VelocityEnvelope
{
  double linear_min{-1.0};
  double linear_max{1.0};
  double theta_min{-2.0};
  double theta_max{2.0};
};
struct Coverage
{
  std::size_t samples{0};
  std::size_t uncovered{0};
  std::size_t overlapping{0};
  std::vector<std::string> shadowed;
  std::vector<std::string> unreachable;
  std::optional<Velocity> uncovered_example;
  bool stationary{false};
  bool last_covers_envelope{false};
};
bool velocityMatches(const YAML::Node & entry, bool holonomic, const Velocity & velocity);
VelocitySelection evaluateVelocity(
  const YAML::Node & zone, const Velocity & velocity,
  Distribution target,
  std::optional<std::string> previous = std::nullopt);
Coverage analyzeCoverage(const YAML::Node & zone, VelocityEnvelope envelope = {});
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__VELOCITY_POLYGON_EVALUATOR_HPP_
