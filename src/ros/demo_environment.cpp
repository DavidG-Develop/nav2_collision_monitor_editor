#include "nav2_collision_monitor_editor/demo_environment.hpp"

#include <cmath>
#include <memory>

#include "rclcpp_components/register_node_macro.hpp"


namespace nav2_collision_monitor_editor
{
DemoEnvironment::DemoEnvironment(const rclcpp::NodeOptions & options)
: Node("collision_editor_demo", options)
{
  frame_ = declare_parameter("base_frame", "demo_base");
  publish_velocity_ = declare_parameter("publish_demo_velocity", false);
  // Deliberately isolated demo names; launch files never remap them to robot command topics.
  scan_ = create_publisher<sensor_msgs::msg::LaserScan>("/collision_editor_demo/scan",
                                                        rclcpp::QoS(5).reliable());
  footprint_ =
    create_publisher<geometry_msgs::msg::PolygonStamped>("/collision_editor_demo/footprint", 1);
  if (publish_velocity_) {
    velocity_ =
      create_publisher<geometry_msgs::msg::TwistStamped>("/collision_editor_demo/input", 1);
  }
  timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {publish();});
}
void DemoEnvironment::publish()
{
  auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = now();
  scan->header.frame_id = frame_;
  scan->angle_min = -std::acos(-1.0);
  scan->angle_max = std::acos(-1.0);
  scan->angle_increment = (scan->angle_max - scan->angle_min) / 359;
  scan->range_min = 0.05;
  scan->range_max = 10.0;
  scan->scan_time = 0.1;
  phase_ += 0.02;
  scan->ranges.assign(360, 3.0);
  for (int i = 168; i < 192; ++i) {
    scan->ranges[i] = 0.65 + 0.35 * std::sin(phase_);
  }
  scan_->publish(std::move(scan));
  auto footprint = std::make_unique<geometry_msgs::msg::PolygonStamped>();
  footprint->header.stamp = now();
  footprint->header.frame_id = frame_;
  for (auto coordinates :
    {std::pair<double, double>{0.3, 0.2}, {0.3, -0.2}, {-0.3, -0.2}, {-0.3, 0.2}})
  {
    geometry_msgs::msg::Point32 p;
    p.x = coordinates.first;
    p.y = coordinates.second;
    footprint->polygon.points.push_back(p);
  }
  footprint_->publish(std::move(footprint));
  if (velocity_) {
    auto velocity = std::make_unique<geometry_msgs::msg::TwistStamped>();
    velocity->header.stamp = now();
    velocity->header.frame_id = frame_;
    velocity->twist.linear.x = 0.2;
    velocity_->publish(std::move(velocity));
  }
}
}  // namespace nav2_collision_monitor_editor
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_collision_monitor_editor::DemoEnvironment)
