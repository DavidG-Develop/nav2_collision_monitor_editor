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
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"

namespace nav2_collision_monitor_editor
{
namespace
{
using Clock = std::chrono::steady_clock;
using List = rcl_interfaces::srv::ListParameters;
using Get = rcl_interfaces::srv::GetParameters;
using State = lifecycle_msgs::srv::GetState;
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
  mutable std::mutex mutex;
  LiveSnapshot live;
  std::string desired_node, desired_footprint;
  std::map<std::string, std::string> overrides, active_overrides;
  bool want_read{false}, want_refresh{true};
  rclcpp::Client<List>::SharedPtr list_client;
  rclcpp::Client<Get>::SharedPtr get_client;
  rclcpp::Client<State>::SharedPtr state_client;
  struct Pending
  {
    Clock::time_point deadline;
    std::function<void()> cancel;
    std::shared_ptr<bool> done;
  };
  std::vector<Pending> pending;
  std::vector<rclcpp::Client<List>::SharedPtr> probes;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_subscription;
  std::string footprint_topic;
  std::size_t generation{0};
  bool reading{false}, lifecycle_pending{false};
  Clock::time_point graph_time{}, lifecycle_time{}, input_time{}, output_time{}, state_time{};
  std::map<std::string, Clock::time_point> source_time, first_source_time;
  std::map<std::string, double> source_timeout;

  explicit Impl(rclcpp::Node::SharedPtr n)
  : node(std::move(n)), executor(rclcpp::ExecutorOptions())
  {
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor.add_callback_group(group, node->get_node_base_interface());
    timer = node->create_wall_timer(std::chrono::milliseconds(200), [this]() {tick();}, group);
    thread = std::thread([this]() {
          try {
            executor.spin();
          } catch (const std::exception & e) {
            std::lock_guard<std::mutex> lock(mutex);
            live.status = e.what();
          }
    });
  }
  ~Impl()
  {
    timer->cancel();
    executor.cancel();
    if (thread.joinable()) {
      thread.join();
    }
    for (auto & p : pending) {
      p.cancel();
    }
    subscriptions.clear();
    footprint_subscription.reset();
    executor.remove_callback_group(group);
  }
  template<typename Service, typename Callback>
  void request(
    const std::shared_ptr<rclcpp::Client<Service>> & client,
    const std::shared_ptr<typename Service::Request> & req, Callback callback)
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
        [client, id]() {client->remove_pending_request(id);}, done});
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
    footprint_subscription.reset();
    footprint_topic.clear();
    reading = false;
    lifecycle_pending = false;
    list_client.reset();
    get_client.reset();
    state_client.reset();
    source_time.clear();
    first_source_time.clear();
    source_timeout.clear();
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
      if (probes.size() >= 64) {
        break;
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
    auto req = std::make_shared<List::Request>();
    req->depth = 0;
    request<List>(list_client, req, [this](const List::Response::SharedPtr response) {
        auto names = std::make_shared<std::vector<std::string>>(response->result.names);
        if (names->size() > 8192) {
          throw std::runtime_error("Node has more than 8192 parameters; read refused");
        }
        readBatch(names, 0, std::make_shared<YAML::Node>(YAML::NodeType::Map));
    });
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
        });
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
    if (found->second.size() != 1) {
      std::lock_guard<std::mutex> lock(mutex);
      live.status = "Ambiguous velocity topic types: " + topic;
      return;
    }
    const auto type = found->second.front();
    auto callback = [this, input](const geometry_msgs::msg::Twist & msg) {
        std::lock_guard<std::mutex> lock(mutex);
        (input ? live.input : live.output) = Velocity{msg.linear.x, msg.linear.y, msg.angular.z};
        (input ? input_time : output_time) = Clock::now();
      };
    if (type == "geometry_msgs/msg/Twist") {
      subscriptions.push_back(subscribe<geometry_msgs::msg::Twist>(
          topic, [callback](geometry_msgs::msg::Twist::ConstSharedPtr msg) {callback(*msg);}));
    } else if (type == "geometry_msgs/msg/TwistStamped") {
      subscriptions.push_back(subscribe<geometry_msgs::msg::TwistStamped>(
          topic, [callback](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
            callback(msg->twist);
          }));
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
        status.stamp_age = (node->now() - rclcpp::Time(msg->header.stamp)).seconds();
        }));
  }
  void monitor(const YAML::Node & p)
  {
    subscriptions.clear();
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
      live.action = "Unavailable";
      live.triggered_polygon.clear();
    }
    auto resolved = [&](const std::string & role, const std::string & fallback) {
        auto it = active_overrides.find(role);
        return resolveTopic(
          target, it != active_overrides.end() && !it->second.empty() ? it->second : fallback);
      };
    velocityTopic(resolved("input", stringValue(p, "cmd_vel_in_topic", "cmd_vel_smoothed")),
                  true);
    velocityTopic(resolved("output", stringValue(p, "cmd_vel_out_topic", "cmd_vel")), false);
    auto state_topic = resolved("state", stringValue(p, "state_topic"));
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
  void tick()
  {
    try {
      std::string target, footprint_request;
      bool refresh_request, read_request;
      std::map<std::string, std::string> new_overrides;
      {
        std::lock_guard<std::mutex> lock(mutex);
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
          it = pending.erase(it);
          reading = false;
          lifecycle_pending = false;
          std::lock_guard<std::mutex> lock(mutex);
          live.status = "ROS request timed out; retry is available";
        } else {
          ++it;
        }
      }
      if (refresh_request || age(graph_time) > 5 || graph_time == Clock::time_point{}) {
        discover();
        graph_time = Clock::now();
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
      if (new_overrides != active_overrides) {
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
      for (auto & entry : live.sources) {
        auto & source = entry.second;
        source.age = age(source_time[entry.first]);
        source.publishers = node->count_publishers(source.topic);
        source.timed_out = source_timeout[entry.first] > 0 &&
          (source.age<0 || source.stamp_age + std::max(0.0, source.age)>
          source_timeout[entry.first]);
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

RosInterface::RosInterface(rclcpp::Node::SharedPtr node)
: impl_(std::make_unique<Impl>(std::move(node))) {}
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
