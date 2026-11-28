#include "nav2_collision_monitor_editor/velocity_polygon_evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

#include "nav2_collision_monitor_editor/compatibility.hpp"


namespace nav2_collision_monitor_editor
{
bool velocityMatches(const YAML::Node & entry, bool holonomic, const Velocity & velocity)
{
  if (!std::isfinite(velocity.x) || !std::isfinite(velocity.y) || !std::isfinite(velocity.theta)) {
    return false;
  }
  for (const auto & key : {"linear_min", "linear_max", "theta_min", "theta_max"}) {
    if (!parameter(entry, key)) {
      return false;
    }
  }
  if (!(velocity.theta >= numberValue(entry, "theta_min") &&
    velocity.theta <= numberValue(entry, "theta_max")))
  {
    return false;
  }
  const double speed = holonomic ? std::hypot(velocity.x, velocity.y) : velocity.x;
  if (!(speed >= numberValue(entry, "linear_min") && speed <= numberValue(entry, "linear_max"))) {
    return false;
  }
  if (!holonomic) {
    return true;
  }
  const double magnitude = std::hypot(velocity.x, velocity.y);
  const double direction = magnitude > 0 ? std::atan2(velocity.y, velocity.x) : 0;
  const double start = numberValue(entry, "direction_start_angle", -std::acos(-1.0));
  const double end = numberValue(entry, "direction_end_angle", std::acos(-1.0));
  return start <= end ? direction >= start && direction <= end :
         direction >= start || direction <= end;
}
VelocitySelection evaluateVelocity(
  const YAML::Node & zone, const Velocity & velocity,
  Distribution target, std::optional<std::string> previous)
{
  VelocitySelection result;
  result.speed = std::hypot(velocity.x, velocity.y);
  result.direction = result.speed > 0 ? std::atan2(velocity.y, velocity.x) : 0;
  const auto names = identifiers(zone, "velocity_polygons");
  for (const auto & name : names) {
    if (velocityMatches(parameter(zone, name), boolValue(zone, "holonomic"), velocity)) {
      result.matches.push_back(name);
    }
  }
  const bool retain = capabilities(target).retain_unmatched && previous &&
    std::find(names.begin(), names.end(), *previous) != names.end();
  if (!result.matches.empty()) {
    result.selected = result.matches.front();
  } else if (retain) {
    result.selected = previous;
    result.retained = true;
  }
  return result;
}
namespace
{
std::vector<double> partition(std::vector<double> points, double min, double max)
{
  points.push_back(min);
  points.push_back(max);
  points.erase(std::remove_if(points.begin(), points.end(),
    [ = ](double v) {return !std::isfinite(v) || v < min || v > max;}),
               points.end());
  std::sort(points.begin(), points.end());
  points.erase(std::unique(points.begin(), points.end()), points.end());
  auto samples = points;
  for (std::size_t i = 1; i < points.size(); ++i) {
    samples.push_back((points[i - 1] + points[i]) / 2.0);
  }
  return samples;
}
}  // namespace
Coverage analyzeCoverage(const YAML::Node & zone, VelocityEnvelope envelope)
{
  if (!std::isfinite(envelope.linear_min) || !std::isfinite(envelope.linear_max) ||
    !std::isfinite(envelope.theta_min) || !std::isfinite(envelope.theta_max) ||
    envelope.linear_min > envelope.linear_max || envelope.theta_min > envelope.theta_max)
  {
    throw std::runtime_error("Invalid expected velocity envelope");
  }
  const auto names = identifiers(zone, "velocity_polygons");
  if (names.size() > 64) {
    throw std::runtime_error("Coverage analysis supports at most 64 ranges");
  }
  const bool holonomic = boolValue(zone, "holonomic");
  std::vector<double> linear{0}, theta{0}, direction{0};
  for (const auto & name : names) {
    const auto entry = parameter(zone, name);
    linear.push_back(numberValue(entry, "linear_min"));
    linear.push_back(numberValue(entry, "linear_max"));
    theta.push_back(numberValue(entry, "theta_min"));
    theta.push_back(numberValue(entry, "theta_max"));
    direction.push_back(numberValue(entry, "direction_start_angle", -std::acos(-1.0)));
    direction.push_back(numberValue(entry, "direction_end_angle", std::acos(-1.0)));
  }
  linear = partition(linear, holonomic ? std::max(0.0, envelope.linear_min) : envelope.linear_min,
                     envelope.linear_max);
  theta = partition(theta, envelope.theta_min, envelope.theta_max);
  direction = holonomic ? partition(direction, -std::acos(-1.0), std::acos(-1.0)) :
    std::vector<double>{0};
  if (linear.size() * theta.size() * direction.size() > 2000000) {
    throw std::runtime_error("Coverage partition exceeds two million cells; reduce range count");
  }
  std::map<std::string, std::size_t> matched, selected;
  Coverage result;
  result.last_covers_envelope = !names.empty();
  for (double l : linear) {
    for (double t : theta) {
      for (double d : direction) {
        Velocity velocity{holonomic ? l * std::cos(d) : l, holonomic ? l * std::sin(d) : 0, t};
        // Evaluate holonomic polar boundaries directly to avoid sin/cos roundoff losing equality.
        std::vector<std::string> matches;
        for (const auto & name : names) {
          auto entry = parameter(zone, name);
          bool match = velocityMatches(entry, holonomic, velocity);
          if (holonomic) {
            double start = numberValue(entry, "direction_start_angle", -std::acos(-1.0));
            double end = numberValue(entry, "direction_end_angle", std::acos(-1.0));
            double angle = l == 0 ? 0 : d;
            match =
              parameter(entry, "linear_min") && parameter(entry, "linear_max") &&
              parameter(entry, "theta_min") && parameter(entry, "theta_max") &&
              l >= numberValue(entry, "linear_min") && l <= numberValue(entry, "linear_max") &&
              t >= numberValue(entry, "theta_min") && t <= numberValue(entry, "theta_max") &&
              (start <= end ? angle >= start && angle <= end : angle >= start || angle <= end);
          }
          if (match) {
            matches.push_back(name);
            ++matched[name];
          }
        }
        ++result.samples;
        if (matches.empty()) {
          ++result.uncovered;
          if (!result.uncovered_example) {
            result.uncovered_example = velocity;
          }
        } else {
          ++selected[matches.front()];
        }
        if (matches.size() > 1) {
          ++result.overlapping;
        }
        if (!names.empty() &&
          std::find(matches.begin(), matches.end(), names.back()) == matches.end())
        {
          result.last_covers_envelope = false;
        }
      }
    }
  }
  for (const auto & name : names) {
    if (!matched[name]) {
      result.unreachable.push_back(name);
    } else if (!selected[name]) {
      result.shadowed.push_back(name);
    }
  }
  result.stationary = !evaluateVelocity(zone, {}, Distribution::Rolling).matches.empty();
  return result;
}
}  // namespace nav2_collision_monitor_editor
