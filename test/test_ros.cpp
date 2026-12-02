#include <unistd.h>

#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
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
  // Advertise parameter services without spinning them, as an unresponsive graph peer.
  auto unrelated = std::make_shared<rclcpp::Node>("unresponsive_discovery_peer", "/isolated");
  auto monitor = std::make_shared<rclcpp::Node>("custom_monitor", "/robot1/navigation");
  monitor->declare_parameter("polygons", std::vector<std::string>{"Stop"});
  monitor->declare_parameter("observation_sources", std::vector<std::string>{"laser"});
  monitor->declare_parameter("base_frame_id", "custom_base");
  monitor->declare_parameter("source_timeout", 2.0);
  monitor->declare_parameter("optional_points", rclcpp::ParameterType::PARAMETER_STRING);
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
    EXPECT_FALSE(cm::parameter(p, "optional_points"));
    EXPECT_NE(interface.snapshot().status.find("optional_points"), std::string::npos);
    EXPECT_EQ(cm::stringValue(p, "base_frame_id"), "custom_base");
    EXPECT_EQ(p["source_timeout"].Scalar(), "2.0");
    EXPECT_EQ(p["custom_doubles"][0].Scalar(), "1.0");
    EXPECT_EQ(p["user_strings"][0].Tag(), "!");
    EXPECT_EQ(cm::stringValue(p, "Stop.action_type"), "stop");
    std::this_thread::sleep_for(std::chrono::milliseconds(3500));
    EXPECT_EQ(interface.snapshot().status.find("Configuration read"), 0u);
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
    interface.setMonitoringEnabled(false);
    ASSERT_TRUE(until([&]() {
        return !interface.snapshot().input && !interface.snapshot().output;
    }));
    const auto revision = interface.snapshot().parameter_revision;
    interface.readConfiguration();
    ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > revision;}));
    EXPECT_TRUE(interface.snapshot().sources.empty());
    interface.setMonitoringEnabled(true);
    ASSERT_TRUE(until([&]() {
        geometry_msgs::msg::Twist sample;
        input->publish(sample);
        return interface.snapshot().input.has_value();
    }));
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
TEST_F(RosTest, ImmediateDestructionDoesNotDependOnExecutorStartup)
{
  auto rviz = std::make_shared<rclcpp::Node>("immediate_shutdown_reader");
  for (int i = 0; i < 32; ++i) {
    auto interface = std::make_unique<cm::RosInterface>(rviz);
    interface->refresh();
    interface.reset();
  }
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(RosTest, NodeContextShutsDownBeforeInterfaceDestruction)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto rviz = std::make_shared<rclcpp::Node>("context_shutdown_reader",
      rclcpp::NodeOptions().context(context));
  const auto callbacks_before = context->get_pre_shutdown_callbacks().size();
  auto interface = std::make_unique<cm::RosInterface>(rviz);
  ASSERT_TRUE(until([&]() {return !interface->snapshot().topics.empty();}));
  EXPECT_EQ(context->get_pre_shutdown_callbacks().size(), callbacks_before + 1);
  EXPECT_TRUE(context->shutdown("RViz shuts ROS down before deleting panels"));
  const auto status = interface->snapshot().status;
  interface->refresh();
  interface->readConfiguration();
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  EXPECT_EQ(interface->snapshot().status, status);
  interface.reset();
  EXPECT_EQ(context->get_pre_shutdown_callbacks().size(), callbacks_before);
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(RosTest, InterfaceDestructionSynchronizesWithContextShutdown)
{
  for (int i = 0; i < 8; ++i) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto rviz = std::make_shared<rclcpp::Node>("concurrent_shutdown_reader",
        rclcpp::NodeOptions().context(context));
    auto interface = std::make_unique<cm::RosInterface>(rviz);
    std::thread shutdown([&]() {context->shutdown("Concurrent panel destruction");});
    interface.reset();
    shutdown.join();
    EXPECT_TRUE(context->get_pre_shutdown_callbacks().empty());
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

TEST_F(RosTest, DiscoverUnconfiguredNamespacedMonitor)
{
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  auto monitor = std::make_shared<rclcpp::Node>("collision_monitor", "/nav", options);
  auto rviz = std::make_shared<rclcpp::Node>("unconfigured_monitor_reader");
  cm::RosInterface interface(rviz);
  ASSERT_TRUE(until([&]() {
      interface.refresh();
      const auto candidates = interface.snapshot().candidates;
      return std::find(candidates.begin(), candidates.end(), "/nav/collision_monitor") !=
             candidates.end();
  }));
  EXPECT_FALSE(interface.snapshot().connected);
}

TEST_F(RosTest, ApproachFootprintsWorkWithoutDetailedMonitoring)
{
  auto node = std::make_shared<rclcpp::Node>("approach_reader", "/isolated/nav");
  auto first = node->create_publisher<geometry_msgs::msg::PolygonStamped>("first_footprint", 1);
  auto second = node->create_publisher<geometry_msgs::msg::PolygonStamped>("second_footprint", 1);
  cm::RosInterface interface(node);
  interface.setMonitoringEnabled(false);
  interface.selectNode("/isolated/nav/custom_monitor");
  interface.setApproachFootprintTopics({{"Approach", "first_footprint"},
      {"OtherApproach", "/isolated/nav/second_footprint"}});
  geometry_msgs::msg::PolygonStamped a, b;
  a.header.frame_id = "first_frame";
  b.header.frame_id = "second_frame";
  geometry_msgs::msg::Point32 point;
  point.x = 0.7; point.y = 0.3; point.z = 0.2;
  a.polygon.points.assign(4, point);
  b.polygon.points.assign(5, point);
  ASSERT_TRUE(until([&]() {
      first->publish(a); second->publish(b);
      const auto live = interface.snapshot();
      return live.approach_footprints.count("Approach") &&
             live.approach_footprints.count("OtherApproach");
  }));
  auto live = interface.snapshot();
  EXPECT_EQ(live.approach_footprints.at("Approach").frame, "first_frame");
  EXPECT_EQ(live.approach_footprints.at("OtherApproach").points.size(), 5u);
  EXPECT_FLOAT_EQ(live.approach_footprints.at("Approach").points.front().z, 0.2);
  EXPECT_TRUE(live.sources.empty());
  EXPECT_FALSE(live.footprint.has_value());
  interface.setApproachFootprintTopics({{"Approach", "second_footprint"}});
  ASSERT_TRUE(until([&]() {
      first->publish(a); second->publish(b);
      auto snapshot = interface.snapshot();
      return snapshot.approach_footprints.count("OtherApproach") == 0 &&
             snapshot.approach_footprints.count("Approach") &&
             snapshot.approach_footprints.at("Approach").frame == "second_frame";
  }));
  interface.setApproachFootprintTopics({});
  ASSERT_TRUE(until([&]() {return interface.snapshot().approach_footprints.empty();}));
}

TEST_F(RosTest, SensorAgesUseMonitorSimulationClockNotRvizWallClock)
{
  auto monitor = std::make_shared<rclcpp::Node>("clock_monitor", "/isolated");
  monitor->set_parameter(rclcpp::Parameter("use_sim_time", true));
  monitor->declare_parameter("polygons", std::vector<std::string>{});
  monitor->declare_parameter("observation_sources", std::vector<std::string>{"laser"});
  monitor->declare_parameter("laser.type", "scan");
  monitor->declare_parameter("laser.topic", "/isolated/test_scan");
  monitor->declare_parameter("source_timeout", 0.5);
  auto scan = monitor->create_publisher<sensor_msgs::msg::LaserScan>("/isolated/test_scan", 1);
  auto clock = monitor->create_publisher<rosgraph_msgs::msg::Clock>("/isolated/test_clock", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  struct Guard
  {
    std::function<void()> cleanup;
    ~Guard() {cleanup();}
  } guard{[&]() {executor.cancel(); server.join();}};
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "/clock:=/isolated/test_clock"});
  auto rviz = std::make_shared<rclcpp::Node>("wall_time_rviz", options);
  ASSERT_GT(rviz->now().seconds(), 1000000000.0);
  cm::RosInterface interface(rviz);
  interface.selectNode("/isolated/clock_monitor");
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {return interface.snapshot().parameter_revision > 0;}));
  sensor_msgs::msg::LaserScan message;
  message.header.frame_id = "laser_frame";
  message.header.stamp.sec = 99; message.header.stamp.nanosec = 900000000;
  ASSERT_TRUE(until([&]() {
      scan->publish(message);
      auto snapshot = interface.snapshot();
      return snapshot.sources.count("laser") && snapshot.sources.at("laser").messages > 0 &&
             snapshot.sources.at("laser").age >= 0 && !snapshot.sources.at("laser").timeout_known;
  }));
  EXPECT_FALSE(interface.snapshot().sources.at("laser").timeout_known);
  rosgraph_msgs::msg::Clock time;
  time.clock.sec = 100;
  ASSERT_TRUE(until([&]() {
      clock->publish(time); scan->publish(message);
      const auto status = interface.snapshot().sources.at("laser");
      return status.stamp_valid && status.timeout_known && !status.timed_out;
  }));
  EXPECT_NEAR(interface.snapshot().sources.at("laser").stamp_age, 0.1, 1e-6);
  time.clock.sec = 101;
  ASSERT_TRUE(until([&]() {
      clock->publish(time); scan->publish(message);
      return interface.snapshot().sources.at("laser").timed_out;
  }));
  message.header.stamp.sec = 101; message.header.stamp.nanosec = 0;
  ASSERT_TRUE(until([&]() {
      clock->publish(time); scan->publish(message);
      const auto status = interface.snapshot().sources.at("laser");
      return status.stamp_valid && !status.timed_out;
  }));
}
TEST_F(RosTest, MixedVelocityTopicsUseSelectedMonitorsEndpointType)
{
  auto monitor = std::make_shared<rclcpp::Node>("mixed_monitor", "/isolated");
  monitor->declare_parameter("polygons", std::vector<std::string>{});
  monitor->declare_parameter("observation_sources", std::vector<std::string>{});
  monitor->declare_parameter("cmd_vel_in_topic", "mixed_input");
  monitor->declare_parameter("cmd_vel_out_topic", "mixed_output");
  auto expected_input = monitor->create_subscription<geometry_msgs::msg::TwistStamped>(
    "mixed_input", 1, [](geometry_msgs::msg::TwistStamped::ConstSharedPtr) {});
  auto expected_output = monitor->create_publisher<geometry_msgs::msg::TwistStamped>("mixed_output",
    1);
  // Fast DDS requires one type per topic within a participant. Model an unrelated
  // process using its own context/participant while keeping the mixed ROS graph.
  auto other_context = std::make_shared<rclcpp::Context>();
  other_context->init(0, nullptr);
  struct ContextGuard
  {
    rclcpp::Context::SharedPtr context;
    ~ContextGuard() {context->shutdown("Mixed-topic fixture finished");}
  } context_guard{other_context};
  auto other = std::make_shared<rclcpp::Node>("unrelated_publisher", "/isolated",
      rclcpp::NodeOptions().context(other_context));
  auto wrong_type = other->create_publisher<geometry_msgs::msg::Twist>("mixed_output", 1);
  auto input = other->create_publisher<geometry_msgs::msg::TwistStamped>("mixed_input", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  struct Guard
  {
    std::function<void()> cleanup;
    ~Guard() {cleanup();}
  } guard{[&]() {executor.cancel(); server.join();}};
  auto rviz = std::make_shared<rclcpp::Node>("mixed_reader");
  cm::RosInterface interface(rviz);
  interface.selectNode("/isolated/mixed_monitor");
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {
      geometry_msgs::msg::TwistStamped command;
      command.twist.linear.x = 0.3;
      input->publish(command); expected_output->publish(command);
      auto snapshot = interface.snapshot();
      return snapshot.parameter_revision > 0 && snapshot.input && snapshot.output &&
             snapshot.output_mixed_types && snapshot.output_publishers == 1;
  }));
  const auto snapshot = interface.snapshot();
  EXPECT_EQ(snapshot.input_type, "geometry_msgs/msg/TwistStamped");
  EXPECT_EQ(snapshot.output_type, "geometry_msgs/msg/TwistStamped");
  EXPECT_EQ(snapshot.input_topic, "/isolated/mixed_input");
  EXPECT_EQ(snapshot.output_topic, "/isolated/mixed_output");
  EXPECT_EQ(snapshot.output_publishers, 1u);
}

TEST_F(RosTest, ReportOnlyModeDoesNotSubscribeToSensorStreams)
{
  auto monitor = std::make_shared<rclcpp::Node>("report_only_monitor", "/isolated");
  monitor->declare_parameter("polygons", std::vector<std::string>{});
  monitor->declare_parameter("observation_sources", std::vector<std::string>{"laser"});
  monitor->declare_parameter("laser.type", "scan");
  monitor->declare_parameter("laser.topic", "/isolated/report_only_scan");
  monitor->declare_parameter("state_topic", "/isolated/report_only_state");
  auto sensor = monitor->create_publisher<sensor_msgs::msg::LaserScan>("/isolated/report_only_scan",
    1);
  auto state = monitor->create_publisher<nav2_msgs::msg::CollisionMonitorState>(
    "/isolated/report_only_state", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  std::thread server([&]() {executor.spin();});
  struct Guard
  {
    std::function<void()> cleanup;
    ~Guard() {cleanup();}
  } guard{[&]() {executor.cancel(); server.join();}};
  auto rviz = std::make_shared<rclcpp::Node>("report_only_reader");
  cm::RosInterface interface(rviz, false);
  interface.selectNode("/isolated/report_only_monitor");
  ASSERT_TRUE(until([&]() {return interface.snapshot().connected;}));
  interface.readConfiguration();
  ASSERT_TRUE(until([&]() {
      nav2_msgs::msg::CollisionMonitorState report;
      report.action_type = nav2_msgs::msg::CollisionMonitorState::STOP;
      report.polygon_name = "VelocityZone";
      state->publish(report);
      return interface.snapshot().action == "stop";
  }));
  const auto snapshot = interface.snapshot();
  EXPECT_EQ(snapshot.triggered_polygon, "VelocityZone");
  EXPECT_TRUE(snapshot.sources.empty());
  EXPECT_EQ(sensor->get_subscription_count(), 0u);
}
