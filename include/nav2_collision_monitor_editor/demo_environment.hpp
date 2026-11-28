#ifndef NAV2_COLLISION_MONITOR_EDITOR__DEMO_ENVIRONMENT_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__DEMO_ENVIRONMENT_HPP_
#include <string>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"


namespace nav2_collision_monitor_editor
{
class DemoEnvironment : public rclcpp::Node
{
public:
  explicit DemoEnvironment(const rclcpp::NodeOptions & options);

private:
  void publish();
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_;
  bool publish_velocity_;
  double phase_{0};
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__DEMO_ENVIRONMENT_HPP_
