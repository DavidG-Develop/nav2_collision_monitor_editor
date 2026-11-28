#include <unistd.h>

#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "gtest/gtest.h"
#include "nav2_collision_monitor_editor/ros_interface.hpp"
#include "nav2_collision_monitor_editor/yaml_handler.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"

namespace cm = nav2_collision_monitor_editor;
namespace
{
bool until(
  const std::function<bool()> & predicate,
  std::chrono::seconds timeout = std::chrono::seconds(12))
{
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return predicate();
}
class RosTest : public ::testing::Test {
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  void TearDown() override {rclcpp::shutdown();}
};
}  // namespace
TEST_F(RosTest, DiscoveryReadMonitoringRestartAndShutdown) {
  auto monitor = std::make_shared<rclcpp::Node>("custom_monitor", "/robot1/navigation");
  monitor->declare_parameter("polygons", std::vector<std::string>{"Stop"});
  monitor->declare_parameter("observation_sources", std::vector<std::string>{"laser"});
  monitor->declare_parameter("base_frame_id", "custom_base");
  monitor->declare_parameter("source_timeout", 2.0);
  monitor->declare_parameter("custom_doubles", std::vector<double>{1.0, 2.0});
  monitor->declare_parameter("user_strings", std::vector<std::string>{"001", "true"});
  monitor->declare_parameter("Stop.type", "polygon");
  monitor->declare_parameter("Stop.action_type", "stop");
  monitor->declare_parameter("cmd_vel_in_topic", "preview_in");
  monitor->declare_parameter("cmd_vel_out_topic", "preview_out");
  monitor->declare_parameter("state_topic", "state");
  auto input = monitor->create_publisher<geometry_msgs::msg::Twist>("preview_in", 1);
  auto output = monitor->create_publisher<geometry_msgs::msg::TwistStamped>("preview_out", 1);
  auto state = monitor->create_publisher<nav2_msgs::msg::CollisionMonitorState>("state", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  auto cleanup = [&]() {
      executor.cancel();
      if (server.joinable()) {
        server.join();
      }
    };
  // Always join the executor, including after assertion failure.
  struct Guard
  {
    std::function<void()> fn;
    ~Guard() {fn();}
  } guard{cleanup};
  auto rviz = std::make_shared<rclcpp::Node>("editor_test");
  {
    cm::RosInterface interface(rviz);
    interface.selectNode("/robot1/navigation/custom_monitor");
    ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
    interface.refresh();
    ASSERT_TRUE(until([&]() {
        auto candidates = interface.snapshot().candidates;
        return std::find(candidates.begin(), candidates.end(),
                       "/robot1/navigation/custom_monitor") != candidates.end();
    }));
    interface.readConfiguration();
    ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > 0;}));
    auto p = interface.snapshot().parameters;
    EXPECT_EQ(cm::stringValue(p, "base_frame_id"), "custom_base");
    EXPECT_EQ(p["source_timeout"].Scalar(), "2.0");
    EXPECT_EQ(p["custom_doubles"][0].Scalar(), "1.0");
    EXPECT_EQ(p["user_strings"][0].Tag(), "!");
    EXPECT_EQ(cm::stringValue(p, "Stop.action_type"), "stop");
    ASSERT_TRUE(until([&]() {
        geometry_msgs::msg::Twist in;
        in.linear.x = 0.5;
        input->publish(in);
        geometry_msgs::msg::TwistStamped out;
        out.twist.linear.x = 0.2;
        output->publish(out);
        nav2_msgs::msg::CollisionMonitorState s;
        s.action_type = 2;
        s.polygon_name = "Stop";
        state->publish(s);
        auto live = interface.snapshot();
        return live.input && live.output && live.action == "slowdown";
    }));
    auto live = interface.snapshot();
    EXPECT_DOUBLE_EQ(live.input->x, 0.5);
    EXPECT_DOUBLE_EQ(live.output->x, 0.2);
    EXPECT_EQ(live.input_type, "geometry_msgs/msg/Twist");
    EXPECT_EQ(live.output_type, "geometry_msgs/msg/TwistStamped");
    EXPECT_EQ(live.triggered_polygon, "Stop");
    interface.selectNode("/robot1/navigation/missing");
    ASSERT_TRUE(until([&]() {return !interface.snapshot().connected;}));
    EXPECT_FALSE(interface.snapshot().input);
    interface.selectNode("/robot1/navigation/custom_monitor");
    ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
    interface.readConfiguration();
    ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > 0;}));
  }
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(RosTest, MissingServicesAndRepeatedShutdown) {
  auto rviz = std::make_shared<rclcpp::Node>("editor_missing_test");
  for (int i = 0; i < 4; ++i) {
    cm::RosInterface interface(rviz);
    interface.selectNode("/missing/monitor");
    interface.readConfiguration();
    std::this_thread::sleep_for(std::chrono::milliseconds(230));
    EXPECT_FALSE(interface.snapshot().connected);
  }
}
TEST_F(RosTest, RealNodeDisappearanceAndRestart) {
  auto rviz = std::make_shared<rclcpp::Node>("restart_reader");
  cm::RosInterface interface(rviz);
  interface.selectNode("/isolated/restarting_monitor");
  rclcpp::executors::SingleThreadedExecutor executor;
  auto monitor = std::make_shared<rclcpp::Node>("restarting_monitor", "/isolated");
  monitor->declare_parameter("revision", 1);
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  struct Guard
  {
    std::function<void()> fn;
    ~Guard() {fn();}
  } guard{[&]() {
      executor.cancel();
      if (server.joinable()) {
        server.join();
      }
    }};
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > 0;}));
  EXPECT_DOUBLE_EQ(cm::numberValue(interface.snapshot().parameters, "revision"), 1);
  executor.cancel();
  server.join();
  executor.remove_node(monitor);
  monitor.reset();
  ASSERT_TRUE(until([&]() {return !interface.snapshot().connected;}));
  monitor = std::make_shared<rclcpp::Node>("restarting_monitor", "/isolated");
  monitor->declare_parameter("revision", 2);
  executor.add_node(monitor);
  server = std::thread([&]() {executor.spin();});
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > 0;}));
  EXPECT_DOUBLE_EQ(cm::numberValue(interface.snapshot().parameters, "revision"), 2);
}
TEST(ConnectedValidation, MissingTopicsAndResolvedFeedback) {
  cm::Configuration config;
  cm::setParameter(config.parameters(), "cmd_vel_in_topic", YAML::Node("/robot/in"));
  cm::setParameter(config.parameters(), "cmd_vel_out_topic", YAML::Node("in"));
  cm::setParameter(config.parameters(), "observation_sources", YAML::Load("[scan]"));
  cm::LiveSnapshot live;
  live.node = "/robot/monitor";
  live.connected = true;
  auto results = cm::validateConnected(config, live);
  EXPECT_TRUE(cm::hasErrors(results));
  EXPECT_GE(results.size(), 2u);
}
TEST_F(RosTest, PartialResponsesAndTimeoutsLeaveSnapshotUnchanged) {
  using List = rcl_interfaces::srv::ListParameters;
  using Get = rcl_interfaces::srv::GetParameters;
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  auto monitor = std::make_shared<rclcpp::Node>("unreliable_monitor", "/isolated", options);
  auto list = monitor->create_service<List>(
      "~/list_parameters",
    [](const std::shared_ptr<List::Request> request, std::shared_ptr<List::Response> response) {
      (void)request;
      response->result.names = {"x"};
      });
  auto get = monitor->create_service<Get>(
      "~/get_parameters",
    [](const std::shared_ptr<Get::Request> request, std::shared_ptr<Get::Response> response) {
      (void)request;
      response->values.clear();
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  struct Guard
  {
    std::function<void()> fn;
    ~Guard() {fn();}
  } guard{[&]() {
      executor.cancel();
      if (server.joinable()) {
        server.join();
      }
    }};
  auto rviz = std::make_shared<rclcpp::Node>("timeout_reader");
  cm::RosInterface interface(rviz);
  interface.selectNode("/isolated/unreliable_monitor");
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {
      return interface.snapshot().status.find("Partial parameter") != std::string::npos;
  }));
  EXPECT_EQ(interface.snapshot().parameter_revision, 0u);
  get.reset();
  get = monitor->create_service<Get>("~/get_parameters",
      [](const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<Get::Request> request) {
                                       // Deliberately defer and never send a response. The server
                                       // executor remains responsive.
        (void)header;
        (void)request;
                                     });
  interface.readConfiguration();
  ASSERT_TRUE(until(
      [&]() {return interface.snapshot().status.find("timed out") != std::string::npos;}));
  EXPECT_EQ(interface.snapshot().parameter_revision, 0u);
}
TEST(RosYaml, ExportRetainsActualRosParameterTypes) {
  auto config = cm::Configuration::parse(
      "m:\n  ros__parameters:\n    text: '001'\n    bool_text: 'true'\n"
      "    number: 1\n    real: 1.0\n    enabled: false\n    reals: [1.0, 2.0]\n");
  cm::setParameter(config.parameters(), "constructed_real", cm::doubleNode(2.0));
  const auto path = std::filesystem::temp_directory_path() /
    ("editor_ros_types_" + std::to_string(getpid()) + ".yaml");
  std::filesystem::remove(path);
  cm::saveYaml(config, path);
  auto parameters = rclcpp::parameter_map_from_yaml_file(path.string()).at("/m");
  std::filesystem::remove(path);
  std::map<std::string, rclcpp::ParameterType> types;
  for (const auto & p : parameters) {
    types[p.get_name()] = p.get_type();
  }
  EXPECT_EQ(types["text"], rclcpp::ParameterType::PARAMETER_STRING);
  EXPECT_EQ(types["bool_text"], rclcpp::ParameterType::PARAMETER_STRING);
  EXPECT_EQ(types["number"], rclcpp::ParameterType::PARAMETER_INTEGER);
  EXPECT_EQ(types["real"], rclcpp::ParameterType::PARAMETER_DOUBLE);
  EXPECT_EQ(types["constructed_real"], rclcpp::ParameterType::PARAMETER_DOUBLE);
  EXPECT_EQ(types["enabled"], rclcpp::ParameterType::PARAMETER_BOOL);
  EXPECT_EQ(types["reals"], rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
}
TEST(TopicResolution, NamespacesAbsoluteAndPrivate) {
  EXPECT_EQ(cm::RosInterface::resolveTopic("/robot/nav/monitor", "input"), "/robot/nav/input");
  EXPECT_EQ(cm::RosInterface::resolveTopic("/robot/nav/monitor", "/input"), "/input");
  EXPECT_EQ(cm::RosInterface::resolveTopic("/robot/nav/monitor", "~/state"),
            "/robot/nav/monitor/state");
}
