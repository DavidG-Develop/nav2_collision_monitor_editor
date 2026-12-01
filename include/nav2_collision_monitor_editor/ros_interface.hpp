#ifndef NAV2_COLLISION_MONITOR_EDITOR__ROS_INTERFACE_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__ROS_INTERFACE_HPP_
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"
#include "nav2_collision_monitor_editor/configuration_validator.hpp"
#include "rclcpp/rclcpp.hpp"


namespace nav2_collision_monitor_editor
{
struct LivePolygon
{
  Polygon points;
  std::string frame;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point received;
};
struct SourceStatus
{
  std::string topic, type, frame, qos;
  std::size_t publishers{0};
  std::size_t messages{0};
  double hz{0};
  double age{-1};
  double stamp_age{-1};
  bool tf_available{false};
  bool timed_out{false};
  bool timeout_known{false}, stamp_valid{false};
  std::string timing_status;
};
struct LiveSnapshot
{
  std::vector<std::string> candidates;
  std::map<std::string, std::vector<std::string>> topics;
  std::map<std::string, SourceStatus> sources;
  std::map<std::string, LivePolygon> polygons;
  std::map<std::string, LivePolygon> approach_footprints;
  std::optional<LivePolygon> footprint;
  std::optional<Velocity> input, output;
  double input_age{-1}, output_age{-1}, state_age{-1};
  std::string node, status{"Offline"}, lifecycle{"Unavailable"};
  std::string action{"Unavailable"}, triggered_polygon;
  std::string input_type, output_type;
  std::string input_topic, output_topic, state_topic, clock_status;
  std::size_t input_publishers{0}, output_publishers{0}, state_publishers{0};
  bool output_mixed_types{false};
  YAML::Node parameters;
  std::size_t parameter_revision{0};
  bool connected{false};
};
std::vector<ValidationResult> validateConnected(
  const Configuration & draft,
  const LiveSnapshot & live);

// Executes only its own callback group; the RViz node is never added to a second executor.
class RosInterface
{
public:
  explicit RosInterface(rclcpp::Node::SharedPtr node, bool source_diagnostics = true);
  ~RosInterface();
  RosInterface(const RosInterface &) = delete;
  RosInterface & operator=(const RosInterface &) = delete;
  void selectNode(const std::string & fully_qualified_name);
  void refresh();
  void readConfiguration();
  void setMonitoringEnabled(bool enabled);
  void setFootprintTopic(const std::string & topic);
  void setApproachFootprintTopics(const std::map<std::string, std::string> & topics);
  void setTopicOverride(const std::string & role, const std::string & topic);
  LiveSnapshot snapshot() const;
  static std::string resolveTopic(const std::string & node, const std::string & topic);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__ROS_INTERFACE_HPP_
