#include "nav2_collision_monitor_editor/ros_interface.hpp"

#include <algorithm>
#include <atomic>
#include <future>
#include <mutex>
#include <thread>
#include <utility>

#include "geometry_msgs/msg/polygon_instance_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_collision_monitor_editor/compatibility.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/get_parameter_types.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace nav2_collision_monitor_editor
{
namespace
{
using Clock = std::chrono::steady_clock;
using List = rcl_interfaces::srv::ListParameters;
using Get = rcl_interfaces::srv::GetParameters;
using State = lifecycle_msgs::srv::GetState;
using Types = rcl_interfaces::srv::GetParameterTypes;
rclcpp::ExecutorOptions executorOptions(const rclcpp::Node::SharedPtr & node)
{
  rclcpp::ExecutorOptions options;
  options.context = node->get_node_base_interface()->get_context();
  return options;
}
double age(Clock::time_point time)
{
  return time == Clock::time_point{} ? -1 :
         std::chrono::duration<double>(Clock::now() - time).count();
}
YAML::Node yamlValue(const rcl_interfaces::msg::ParameterValue & value)
{
  rclcpp::ParameterValue v(value);
  YAML::Node node;
  switch (v.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
      node = v.get<bool>();
      break;
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      node = v.get<int64_t>();
      break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      node.reset(doubleNode(v.get<double>()));
      break;
    case rclcpp::ParameterType::PARAMETER_STRING:
      node = v.get<std::string>();
      node.SetTag("tag:yaml.org,2002:str");
      break;
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
      node = v.get<std::vector<bool>>();
      break;
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
      node = v.get<std::vector<int64_t>>();
      break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      node = YAML::Node(YAML::NodeType::Sequence);
      for (double value : v.get<std::vector<double>>()) {
        node.push_back(doubleNode(value));
      }
      break;
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      node = YAML::Node(YAML::NodeType::Sequence);
      for (const auto & value : v.get<std::vector<std::string>>()) {
        YAML::Node text(value); text.SetTag("!"); node.push_back(text);
      }
      break;
    case rclcpp::ParameterType::PARAMETER_BYTE_ARRAY:
      throw std::runtime_error(
          "Native ROS parameter YAML cannot represent byte arrays; "
        "configuration read was not committed");
    default:
      return YAML::Node(YAML::NodeType::Undefined);
  }
  return node;
}
}  // namespace

struct RosInterface::Impl
{
  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::TimerBase::SharedPtr timer;
  std::thread thread;
  std::atomic<bool> stopping{false};
  std::once_flag stop_flag;
  std::optional<rclcpp::PreShutdownCallbackHandle> pre_shutdown;
  mutable std::mutex mutex;
  LiveSnapshot live;
  std::string desired_node, desired_footprint;
  std::map<std::string, std::string> overrides, active_overrides;
  bool want_read{false}, want_refresh{true};
  bool desired_monitoring{true}, monitoring_enabled{true};
  rclcpp::Client<List>::SharedPtr list_client;
  rclcpp::Client<Get>::SharedPtr get_client;
  rclcpp::Client<Types>::SharedPtr types_client;
  std::vector<std::string> uninitialized;
  rclcpp::Client<State>::SharedPtr state_client;
  struct Pending
  {
    Clock::time_point deadline;
    std::function<void()> cancel;
    std::shared_ptr<bool> done;
    std::string configuration_service;
  };
  std::vector<Pending> pending;
  std::vector<rclcpp::Client<List>::SharedPtr> probes;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_subscription;
  std::string footprint_topic;
  std::map<std::string, std::string> desired_approach_topics, active_approach_topics;
  std::map<std::string, rclcpp::SubscriptionBase::SharedPtr> approach_subscriptions;
  std::size_t generation{0};
  bool reading{false}, lifecycle_pending{false};
  Clock::time_point graph_time{}, lifecycle_time{}, input_time{}, output_time{}, state_time{};
  std::map<std::string, Clock::time_point> source_time, first_source_time;
  std::map<std::string, double> source_timeout;
  std::map<std::string, rclcpp::Time> source_stamp;
  bool monitor_sim_time{false};
  const bool source_diagnostics;
  std::optional<rclcpp::Time> simulation_time;
  rclcpp::Clock system_clock{RCL_SYSTEM_TIME};
  std::map<bool, rclcpp::SubscriptionBase::SharedPtr> velocity_subscriptions;

  Impl(rclcpp::Node::SharedPtr n, bool diagnostics)
  : node(std::move(n)), executor(executorOptions(node)), source_diagnostics(diagnostics)
  {
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor.add_callback_group(group, node->get_node_base_interface());
    timer = node->create_wall_timer(std::chrono::milliseconds(200), [this]() {tick();}, group);
    thread = std::thread([this]() {
          try {
            // cancel() can run before spin starts and its wakeup can be lost.
            // Bound each wait and keep a separate stop flag for that startup race.
            while (!stopping.load() &&
            node->get_node_base_interface()->get_context()->is_valid())
            {
              executor.spin_once(std::chrono::milliseconds(50));
            }
          } catch (const std::exception & e) {
            std::lock_guard<std::mutex> lock(mutex);
            live.status = e.what();
          }
    });
    const auto context = node->get_node_base_interface()->get_context();
    pre_shutdown = context->add_pre_shutdown_callback([this]() {stop();});
    if (!context->is_valid()) {stop();}
  }
  void stop()
  {
    std::call_once(stop_flag, [this]() {
        stopping.store(true);
        timer->cancel();
        executor.cancel();
        if (thread.joinable()) {thread.join();}
    });
  }
  ~Impl()
  {
    // Removal synchronizes with an in-flight pre-shutdown callback before members die.
    if (pre_shutdown) {
      node->get_node_base_interface()->get_context()->remove_pre_shutdown_callback(*pre_shutdown);
    }
    stop();
    for (auto & p : pending) {
      p.cancel();
    }
    subscriptions.clear();
    velocity_subscriptions.clear();
    footprint_subscription.reset();
    executor.remove_callback_group(group);
  }
  template<typename Service, typename Callback>
  void request(
    const std::shared_ptr<rclcpp::Client<Service>> & client,
    const std::shared_ptr<typename Service::Request> & req, Callback callback,
    bool configuration_request = false)
  {
    auto done = std::make_shared<bool>(false);
    const auto current_generation = generation;
    auto future =
      client->async_send_request(req, [this, done, callback, current_generation](
          typename rclcpp::Client<Service>::SharedFuture f) {
          *done = true;
          if (current_generation != generation) {
            return;
          }
          try {
            callback(f.get());
          } catch (const std::exception & e) {
            std::lock_guard<std::mutex> lock(mutex);
            live.status = e.what();
            reading = false;
          }
        });
    const auto id = future.request_id;
    pending.push_back({Clock::now() + std::chrono::seconds(3),
        [client, id]() {client->remove_pending_request(id);}, done,
        configuration_request ? client->get_service_name() : ""});
  }
  void select(const std::string & target)
  {
    ++generation;
    for (auto & p : pending) {
      p.cancel();
    }
    pending.clear();
    probes.clear();
    subscriptions.clear();
    velocity_subscriptions.clear();
    footprint_subscription.reset();
    approach_subscriptions.clear();
    active_approach_topics.clear();
    footprint_topic.clear();
    reading = false;
    lifecycle_pending = false;
    list_client.reset();
    get_client.reset();
    types_client.reset();
    state_client.reset();
    source_time.clear();
    first_source_time.clear();
    source_timeout.clear();
    source_stamp.clear();
    simulation_time.reset();
    input_time = {};
    output_time = {};
    state_time = {};
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto candidates = live.candidates;
      auto topics = live.topics;
      live = LiveSnapshot{};
      live.candidates = candidates;
      live.topics = topics;
      live.node = target;
    }
    if (target.empty()) {
      return;
    }
    try {
      list_client =
        node->create_client<List>(target + "/list_parameters", rclcpp::ServicesQoS(), group);
      get_client =
        node->create_client<Get>(target + "/get_parameters", rclcpp::ServicesQoS(), group);
      types_client =
        node->create_client<Types>(target + "/get_parameter_types", rclcpp::ServicesQoS(), group);
      state_client =
        node->create_client<State>(target + "/get_state", rclcpp::ServicesQoS(), group);
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(mutex);
      live.status = e.what();
    }
  }
  void discover()
  {
    auto topics = node->get_topic_names_and_types();
    {
      std::lock_guard<std::mutex> lock(mutex);
      live.topics = topics;
      live.candidates.clear();
    }
    probes.clear();
    const auto nodes = node->get_node_names();
    for (const auto & target : nodes) {
      // Lifecycle nodes may not declare monitor parameters until configured.
      // Keep conventional names discoverable even before parameter services are ready.
      if (target.substr(target.find_last_of('/') + 1) == "collision_monitor") {
        std::lock_guard<std::mutex> lock(mutex);
        if (std::find(live.candidates.begin(), live.candidates.end(), target) ==
          live.candidates.end())
        {
          live.candidates.push_back(target);
        }
      }
      if (probes.size() >= 64) {
        continue;
      }
      auto client =
        node->create_client<List>(target + "/list_parameters", rclcpp::ServicesQoS(), group);
      if (!client->service_is_ready()) {
        continue;
      }
      probes.push_back(client);
      auto req = std::make_shared<List::Request>();
      req->depth = 1;
      request<List>(client, req, [this, target](const List::Response::SharedPtr response) {
          const auto & names = response->result.names;
          if (std::find(names.begin(), names.end(), "polygons") != names.end() &&
          std::find(names.begin(), names.end(), "observation_sources") != names.end())
          {
            std::lock_guard<std::mutex> lock(mutex);
            if (std::find(live.candidates.begin(), live.candidates.end(), target) ==
            live.candidates.end())
            {
              live.candidates.push_back(target);
            }
          }
      });
    }
  }
  void read()
  {
    if (reading || !list_client || !get_client || !list_client->service_is_ready() ||
      !get_client->service_is_ready())
    {
      return;
    }
    reading = true;
    uninitialized.clear();
    auto req = std::make_shared<List::Request>();
    req->depth = 0;
    request<List>(list_client, req, [this](const List::Response::SharedPtr response) {
        auto names = std::make_shared<std::vector<std::string>>(response->result.names);
        if (names->size() > 8192) {
          throw std::runtime_error("Node has more than 8192 parameters; read refused");
        }
        if (!types_client || !types_client->service_is_ready()) {
          readBatch(names, 0, std::make_shared<YAML::Node>(YAML::NodeType::Map));
          return;
        }
        auto types = std::make_shared<Types::Request>();
        types->names = *names;
        request<Types>(types_client, types,
        [this, names](const Types::Response::SharedPtr result) {
          if (result->types.size() != names->size()) {
            throw std::runtime_error("Partial parameter type response; draft left unchanged");
          }
          auto initialized = std::make_shared<std::vector<std::string>>();
          for (std::size_t i = 0; i < names->size(); ++i) {
            if (result->types[i] == rclcpp::ParameterType::PARAMETER_NOT_SET) {
              uninitialized.push_back((*names)[i]);
            } else {
              initialized->push_back((*names)[i]);
            }
          }
          readBatch(initialized, 0, std::make_shared<YAML::Node>(YAML::NodeType::Map));
          }, true);
    }, true);
  }
  void readBatch(
    const std::shared_ptr<std::vector<std::string>> & names, std::size_t offset,
    const std::shared_ptr<YAML::Node> & values)
  {
    if (offset == names->size()) {
      reading = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        live.parameters.reset(YAML::Clone(*values));
        ++live.parameter_revision;
        live.status = "Configuration read; monitoring is passive";
        if (!uninitialized.empty()) {
          live.status += "; omitted uninitialized parameters:";
          for (const auto & name : uninitialized) {
            live.status += " " + name;
          }
        }
      }
      monitor(*values);
      return;
    }
    auto req = std::make_shared<Get::Request>();
    const auto end = std::min(offset + 128, names->size());
    req->names.assign(names->begin() + offset, names->begin() + end);
    request<Get>(
        get_client, req,
      [this, names, offset, end, values, req](const Get::Response::SharedPtr response) {
        if (response->values.size() != req->names.size()) {
          throw std::runtime_error("Partial parameter response; draft left unchanged");
        }
        for (std::size_t i = 0; i < response->values.size(); ++i) {
          auto value = yamlValue(response->values[i]);
            // Declared-but-uninitialized parameters are omitted, never converted to fake
            // values.
          if (value) {
            setParameter(*values, (*names)[offset + i], value);
          }
        }
        readBatch(names, end, values);
        }, true);
  }
  template<typename Message, typename Callback>
  rclcpp::SubscriptionBase::SharedPtr subscribe(const std::string & topic, Callback callback)
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    return node->create_subscription<Message>(topic, rclcpp::SensorDataQoS(), callback, options);
  }
  void velocityTopic(const std::string & topic, bool input)
  {
    const auto graph = node->get_topic_names_and_types();
    auto found = graph.find(topic);
    if (found == graph.end()) {
      return;
    }
    std::string target;
    {
      std::lock_guard<std::mutex> lock(mutex);
      target = live.node;
      if (!input) {live.output_mixed_types = found->second.size() > 1;}
    }
    const auto endpoints = input ? node->get_subscriptions_info_by_topic(topic) :
      node->get_publishers_info_by_topic(topic);
    std::string type;
    for (const auto & endpoint : endpoints) {
      const auto name = (endpoint.node_namespace() == "/" ? "/" : endpoint.node_namespace() + "/") +
        endpoint.node_name();
      if (name == target) {
        if (!type.empty() && type != endpoint.topic_type()) {
          type.clear(); break;
        }
        type = endpoint.topic_type();
      }
    }
    if (type.empty() && found->second.size() == 1) {type = found->second.front();}
    if (type.empty()) {
      std::lock_guard<std::mutex> lock(mutex);
      live.status = "Ambiguous velocity topic types: " + topic;
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (velocity_subscriptions.count(input) &&
        (input ? live.input_type : live.output_type) == type)
      {
        return;
      }
    }
    auto callback = [this, input](const geometry_msgs::msg::Twist & msg) {
        std::lock_guard<std::mutex> lock(mutex);
        (input ? live.input : live.output) = Velocity{msg.linear.x, msg.linear.y, msg.angular.z};
        (input ? input_time : output_time) = Clock::now();
      };
    if (type == "geometry_msgs/msg/Twist") {
      velocity_subscriptions[input] = subscribe<geometry_msgs::msg::Twist>(
        topic, [callback](geometry_msgs::msg::Twist::ConstSharedPtr msg) {callback(*msg);});
    } else if (type == "geometry_msgs/msg/TwistStamped") {
      velocity_subscriptions[input] = subscribe<geometry_msgs::msg::TwistStamped>(
        topic, [callback](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          callback(msg->twist);
        });
    } else {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    (input ? live.input_type : live.output_type) = type;
  }
  template<typename Message>
  void sourceTopic(const std::string & name, const std::string & topic)
  {
    subscriptions.push_back(
        subscribe<Message>(topic, [this, name](typename Message::ConstSharedPtr msg) {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex);
        auto & status = live.sources[name];
        if (!status.messages) {
          first_source_time[name] = now;
        }
        ++status.messages;
        status.frame = msg->header.frame_id;
        source_time[name] = now;
        const double seconds =
        std::chrono::duration<double>(now - first_source_time[name]).count();
        status.hz = seconds > 0 && status.messages > 1 ? (status.messages - 1) / seconds : 0;
        source_stamp[name] = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
        }));
  }
  void monitor(const YAML::Node & p)
  {
    subscriptions.clear();
    velocity_subscriptions.clear();
    source_stamp.clear();
    simulation_time.reset();
    input_time = {}; output_time = {}; state_time = {};
    source_time.clear();
    first_source_time.clear();
    source_timeout.clear();
    std::string target;
    {
      std::lock_guard<std::mutex> lock(mutex);
      target = live.node;
      live.sources.clear();
      live.polygons.clear();
      live.input.reset();
      live.output.reset();
      live.input_type.clear();
      live.output_type.clear();
      live.input_topic.clear(); live.output_topic.clear(); live.state_topic.clear();
      live.input_publishers = 0; live.output_publishers = 0; live.state_publishers = 0;
      live.action = "Unavailable";
      live.triggered_polygon.clear();
    }
    if (!monitoring_enabled || !p.IsMap()) {
      return;
    }
    monitor_sim_time = boolValue(p, "use_sim_time", false);
    if (monitor_sim_time && source_diagnostics) {
      subscriptions.push_back(subscribe<rosgraph_msgs::msg::Clock>("/clock",
        [this](rosgraph_msgs::msg::Clock::ConstSharedPtr message) {
          simulation_time = rclcpp::Time(message->clock, RCL_ROS_TIME);
        }));
    }
    auto resolved = [&](const std::string & role, const std::string & fallback) {
        auto it = active_overrides.find(role);
        return resolveTopic(
          target, it != active_overrides.end() && !it->second.empty() ? it->second : fallback);
      };
    const auto input_topic = resolved("input",
        stringValue(p, "cmd_vel_in_topic", "cmd_vel_smoothed"));
    const auto output_topic = resolved("output", stringValue(p, "cmd_vel_out_topic", "cmd_vel"));
    auto state_topic = resolved("state", stringValue(p, "state_topic"));
    {
      std::lock_guard<std::mutex> lock(mutex);
      live.input_topic = input_topic; live.output_topic = output_topic;
      live.state_topic = state_topic;
    }
    velocityTopic(input_topic, true);
    velocityTopic(output_topic, false);
    if (!state_topic.empty()) {
      subscriptions.push_back(subscribe<nav2_msgs::msg::CollisionMonitorState>(
          state_topic, [this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr msg) {
            static const std::vector<std::string> actions{"none", "stop", "slowdown", "approach",
              "limit"};
            std::lock_guard<std::mutex> lock(mutex);
            state_time = Clock::now();
            live.action =
            msg->action_type < actions.size() ? actions[msg->action_type] : "Unknown action";
            live.triggered_polygon = msg->polygon_name;
          }));
    }
    for (const auto & name : identifiers(p, "polygons")) {
      auto zone = parameter(p, name);
      if (!boolValue(zone, "visualize")) {
        continue;
      }
      auto topic = resolved("zone:" + name, stringValue(zone, "polygon_pub_topic", name));
      subscriptions.push_back(subscribe<geometry_msgs::msg::PolygonStamped>(
          topic, [this, name](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
            LivePolygon polygon;
            polygon.frame = msg->header.frame_id;
            polygon.stamp = rclcpp::Time(msg->header.stamp);
            polygon.received = Clock::now();
            for (const auto & p : msg->polygon.points) {
              polygon.points.push_back({p.x, p.y, p.z});
            }
            std::lock_guard<std::mutex> lock(mutex);
            live.polygons[name] = std::move(polygon);
          }));
    }
    if (!source_diagnostics) {return;}
    for (const auto & name : identifiers(p, "observation_sources")) {
      auto source = parameter(p, name);
      const auto type = stringValue(source, "type", "scan");
      const auto topic = resolved("source:" + name, stringValue(source, "topic", "scan"));
      {
        std::lock_guard<std::mutex> lock(mutex);
        live.sources[name].topic = topic;
        live.sources[name].type = sourceMessageType(type);
      }
      source_timeout[name] =
        numberValue(source, "source_timeout", numberValue(p, "source_timeout", 2.0));
      if (type == "scan") {
        sourceTopic<sensor_msgs::msg::LaserScan>(name, topic);
      } else if (type == "pointcloud") {
        sourceTopic<sensor_msgs::msg::PointCloud2>(name, topic);
      } else if (type == "range") {
        sourceTopic<sensor_msgs::msg::Range>(name, topic);
      } else if (type == "polygon") {
        sourceTopic<geometry_msgs::msg::PolygonInstanceStamped>(name, topic);
      }
    }
  }
  void footprint(const std::string & topic)
  {
    footprint_subscription.reset();
    footprint_topic = topic;
    {
      std::lock_guard<std::mutex> lock(mutex);
      live.footprint.reset();
    }
    if (topic.empty()) {
      return;
    }
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    footprint_subscription = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
        topic, rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
        LivePolygon polygon;
        polygon.frame = msg->header.frame_id;
        polygon.stamp = rclcpp::Time(msg->header.stamp);
        polygon.received = Clock::now();
        for (const auto & p : msg->polygon.points) {
          polygon.points.push_back({p.x, p.y, p.z});
        }
        std::lock_guard<std::mutex> lock(mutex);
        live.footprint = std::move(polygon);
        },
        options);
  }
  void approachFootprints(const std::map<std::string, std::string> & topics)
  {
    for (auto it = approach_subscriptions.begin(); it != approach_subscriptions.end(); ) {
      const auto requested = topics.find(it->first);
      if (requested == topics.end() || active_approach_topics[it->first] != requested->second) {
        {
          std::lock_guard<std::mutex> lock(mutex);
          live.approach_footprints.erase(it->first);
        }
        it = approach_subscriptions.erase(it);
      } else {
        ++it;
      }
    }
    active_approach_topics = topics;
    for (const auto & entry : topics) {
      if (entry.second.empty() || approach_subscriptions.count(entry.first)) {
        continue;
      }
      const auto name = entry.first;
      approach_subscriptions[name] = subscribe<geometry_msgs::msg::PolygonStamped>(entry.second,
          [this, name](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
            LivePolygon polygon;
            polygon.frame = msg->header.frame_id;
            polygon.stamp = rclcpp::Time(msg->header.stamp);
            polygon.received = Clock::now();
            for (const auto & point : msg->polygon.points) {
              polygon.points.push_back({point.x, point.y, point.z});
            }
            std::lock_guard<std::mutex> lock(mutex);
            live.approach_footprints[name] = std::move(polygon);
        });
    }
  }
  void tick()
  {
    if (!node->get_node_base_interface()->get_context()->is_valid()) {return;}
    try {
      std::string target, footprint_request;
      bool refresh_request, read_request, monitoring_request;
      std::map<std::string, std::string> new_overrides, approach_requests;
      {
        std::lock_guard<std::mutex> lock(mutex);
        monitoring_request = desired_monitoring;
        approach_requests = desired_approach_topics;
        target = desired_node;
        footprint_request = desired_footprint;
        refresh_request = want_refresh;
        want_refresh = false;
        read_request = want_read;
        want_read = false;
        new_overrides = overrides;
      }
      std::string current;
      {
        std::lock_guard<std::mutex> lock(mutex);
        current = live.node;
      }
      if (target != current) {
        select(target);
      }
      for (auto it = pending.begin(); it != pending.end(); ) {
        if (*it->done) {
          it = pending.erase(it);
        } else if (Clock::now() > it->deadline) {
          it->cancel();
          const auto service = it->configuration_service;
          it = pending.erase(it);
          lifecycle_pending = false;
          if (!service.empty()) {
            reading = false;
            std::lock_guard<std::mutex> lock(mutex);
            live.status = "Configuration request timed out: " + service + "; retry is available";
          }
        } else {
          ++it;
        }
      }
      if (refresh_request || age(graph_time) > 5 || graph_time == Clock::time_point{}) {
        discover();
        graph_time = Clock::now();
        if (monitoring_enabled) {
          std::string input_topic, output_topic;
          {
            std::lock_guard<std::mutex> lock(mutex);
            input_topic = live.input_topic; output_topic = live.output_topic;
          }
          if (!input_topic.empty()) {velocityTopic(input_topic, true);}
          if (!output_topic.empty()) {velocityTopic(output_topic, false);}
        }
      }
      bool available = list_client && get_client && list_client->service_is_ready() &&
        get_client->service_is_ready();
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (live.connected && !available) {
          live.polygons.clear();
          live.action = "Unavailable";
          live.triggered_polygon.clear();
          live.lifecycle = "Unavailable";
          live.input.reset();
          live.output.reset();
          input_time = {}; output_time = {}; state_time = {};
          live.parameters.reset();
          live.parameter_revision = 0;
          subscriptions.clear();
        }
        live.connected = available;
        if (!target.empty() && !available) {
          live.status =
            "Parameter services unavailable (node missing, restarting or disabled services)";
        }
      }
      if (read_request && available) {
        read();
      }
      if (new_overrides != active_overrides || monitoring_request != monitoring_enabled) {
        monitoring_enabled = monitoring_request;
        active_overrides = new_overrides;
        YAML::Node p;
        {
          std::lock_guard<std::mutex> lock(mutex);
          p.reset(YAML::Clone(live.parameters));
        }
        if (p && p.IsMap()) {
          monitor(p);
        }
      }
      for (auto & entry : approach_requests) {
        entry.second = resolveTopic(target, entry.second);
      }
      if (approach_requests != active_approach_topics) {
        approachFootprints(approach_requests);
      }
      const auto resolved_footprint =
        target.empty() ? footprint_request : resolveTopic(target, footprint_request);
      if (resolved_footprint != footprint_topic) {
        footprint(resolved_footprint);
      }
      if (available && !lifecycle_pending &&
        (age(lifecycle_time) > 1 || lifecycle_time == Clock::time_point{}) &&
        state_client->service_is_ready())
      {
        lifecycle_pending = true;
        lifecycle_time = Clock::now();
        request<State>(state_client, std::make_shared<State::Request>(),
          [this](const State::Response::SharedPtr response) {
            lifecycle_pending = false;
            std::lock_guard<std::mutex> lock(mutex);
            live.lifecycle = response->current_state.label;
                       });
      }
      std::lock_guard<std::mutex> lock(mutex);
      live.input_age = age(input_time);
      live.output_age = age(output_time);
      live.state_age = age(state_time);
      auto publishers = [&](const std::string & topic, const std::string & type) {
          std::size_t count = 0;
          if (topic.empty()) {return count;}
          for (const auto & endpoint : node->get_publishers_info_by_topic(topic)) {
            if (type.empty() || endpoint.topic_type() == type) {++count;}
          }
          return count;
        };
      live.input_publishers = publishers(live.input_topic, live.input_type);
      live.output_publishers = publishers(live.output_topic, live.output_type);
      live.state_publishers = publishers(live.state_topic, "nav2_msgs/msg/CollisionMonitorState");
      const std::optional<double> now = monitor_sim_time ?
        (simulation_time ? std::optional<double>(simulation_time->seconds()) : std::nullopt) :
        std::optional<double>(system_clock.now().seconds());
      live.clock_status = monitor_sim_time ?
        (simulation_time ? "Monitor uses simulation time (/clock)" :
        "Monitor uses simulation time; waiting for /clock") : "Monitor uses system time";
      for (auto & entry : live.sources) {
        auto & source = entry.second;
        source.age = age(source_time[entry.first]);
        source.publishers = node->count_publishers(source.topic);
        const auto stamp = source_stamp.find(entry.first);
        source.stamp_valid = now && stamp != source_stamp.end() && stamp->second.nanoseconds() != 0;
        source.stamp_age = source.stamp_valid ? *now - stamp->second.seconds() : -1;
        source.timeout_known = source_timeout[entry.first] == 0 || source.age < 0 ||
          source.stamp_valid;
        source.timed_out = source_timeout[entry.first] > 0 && source.timeout_known &&
          (source.age<0 || source.stamp_age> source_timeout[entry.first]);
        source.timing_status = source_timeout[entry.first] == 0 ? "Timeout disabled" :
          !now ? "Cannot evaluate stamped age without the monitor clock" :
          !source.stamp_valid ? "No usable sensor timestamp" :
          std::abs(source.stamp_age) >
          86400 ? "Timestamp differs greatly from monitor time; check clocks" :
          source.stamp_age < 0 ? "Timestamp is ahead of monitor time" : "";
        const auto endpoints = node->get_publishers_info_by_topic(source.topic);
        source.qos = "subscriber best_effort/volatile; publishers:";
        for (const auto & endpoint : endpoints) {
          source.qos +=
            endpoint.qos_profile().reliability() == rclcpp::ReliabilityPolicy::Reliable ?
            " reliable" :
            " best_effort";
          source.qos +=
            endpoint.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal ?
            "/transient_local" :
            "/volatile";
        }
      }
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(mutex);
      live.status = e.what();
    }
  }
};

RosInterface::RosInterface(rclcpp::Node::SharedPtr node, bool source_diagnostics)
: impl_(std::make_unique<Impl>(std::move(node), source_diagnostics)) {}
RosInterface::~RosInterface() = default;
void RosInterface::selectNode(const std::string & name)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->desired_node = name;
}
void RosInterface::refresh()
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->want_refresh = true;
}
void RosInterface::setMonitoringEnabled(bool enabled)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->desired_monitoring = enabled;
}
void RosInterface::readConfiguration()
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->want_read = true;
}
void RosInterface::setFootprintTopic(const std::string & topic)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->desired_footprint = topic;
}
void RosInterface::setApproachFootprintTopics(const std::map<std::string, std::string> & topics)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->desired_approach_topics = topics;
}
void RosInterface::setTopicOverride(const std::string & role, const std::string & topic)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->overrides[role] = topic;
}
LiveSnapshot RosInterface::snapshot() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto result = impl_->live;
  result.parameters.reset(YAML::Clone(impl_->live.parameters));
  return result;
}
std::string RosInterface::resolveTopic(const std::string & node, const std::string & topic)
{
  if (topic.empty()) {
    return "";
  }
  const auto slash = node.find_last_of('/');
  const auto name = node.empty() ? "rviz" : node.substr(slash + 1);
  const auto ns = slash == 0 || slash == std::string::npos ? "/" : node.substr(0, slash);
  return rclcpp::expand_topic_or_service_name(topic, name, ns, false);
}
std::vector<ValidationResult> validateConnected(
  const Configuration & draft,
  const LiveSnapshot & live)
{
  std::vector<ValidationResult> result;
  if (live.node.empty()) {
    return result;
  }
  auto warn = [&](const std::string & path, const std::string & explanation) {
      result.push_back({Severity::Warning, path, explanation,
          "Check the live graph, monitor remappings and lifecycle state"});
    };
  if (!live.connected) {
    warn("connection", "Parameter services are unavailable");
    return result;
  }
  if (!live.input_type.empty() && !live.output_type.empty() &&
    live.input_type != live.output_type)
  {
    warn("cmd_vel_out_topic", "Input/output velocity message types differ");
  }
  const auto p = draft.parameters();
  try {
    const auto input = RosInterface::resolveTopic(
        live.node, stringValue(p, "cmd_vel_in_topic", "cmd_vel_smoothed"));
    const auto output =
      RosInterface::resolveTopic(live.node, stringValue(p, "cmd_vel_out_topic", "cmd_vel"));
    if (input == output) {
      result.push_back({Severity::Error, "cmd_vel_out_topic",
          "Resolved velocity topics form a feedback loop",
          "Use distinct resolved topics"});
    }
    for (const auto & name : identifiers(p, "observation_sources")) {
      const auto source = parameter(p, name);
      const auto topic =
        RosInterface::resolveTopic(live.node, stringValue(source, "topic", "scan"));
      const auto found = live.topics.find(topic);
      if (found == live.topics.end()) {
        warn(name + ".topic", "Configured topic is absent from the ROS graph");
      } else {
        const auto expected = sourceMessageType(stringValue(source, "type", "scan"));
        const bool compatible = std::find(found->second.begin(), found->second.end(), expected) !=
          found->second.end();
        if (!compatible) {
          warn(name + ".topic", "Graph topic type is incompatible with the configured source");
        }
      }
      const auto status = live.sources.find(name);
      if (status != live.sources.end()) {
        if (!status->second.frame.empty() && !status->second.tf_available) {
          warn(name + ".topic",
               "Latest transform from sensor to editor base frame is unavailable");
        }
        if (status->second.timed_out) {
          warn(name + ".source_timeout",
               "Independent source timing check reports expired or unreceived data");
        }
      }
    }
  } catch (const std::exception & error) {
    warn("connection", error.what());
  }
  return result;
}
}  // namespace nav2_collision_monitor_editor
