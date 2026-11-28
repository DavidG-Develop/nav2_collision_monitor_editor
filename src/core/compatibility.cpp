#include "nav2_collision_monitor_editor/compatibility.hpp"

#include <cmath>


namespace nav2_collision_monitor_editor
{
namespace
{
using T = ParameterType;
Field field(
  const std::string & key, T type, const YAML::Node & value, const std::string & text,
  bool runtime = false)
{
  YAML::Node typed_value(YAML::NodeType::Undefined);
  if (value && !value.IsNull()) {typed_value.reset(YAML::Clone(value));}
  if (type == T::String && typed_value.IsScalar()) {typed_value.SetTag("!");}
  if (type == T::Double && typed_value.IsScalar()) {
    typed_value.reset(doubleNode(value.as<double>()));
  }
  return {key, type, typed_value, text, runtime};
}
YAML::Node required()
{
  return YAML::Node(YAML::NodeType::Undefined);
}
}  // namespace
Capabilities capabilities(Distribution target)
{
  return {target == Distribution::Jazzy, target != Distribution::Jazzy,
    target != Distribution::Jazzy, 4};
}
std::string distributionName(Distribution target)
{
  switch (target) {
    case Distribution::Jazzy:
      return "Jazzy";
    case Distribution::Lyrical:
      return "Lyrical";
    case Distribution::Rolling:
      return "Rolling";
  }
  return "Unknown";
}
std::vector<Field> nodeFields(Distribution target)
{
  std::vector<Field> f{
    field("base_frame_id", T::String, YAML::Node("base_footprint"),
            "All draft geometry uses this frame."),
    field("odom_frame_id", T::String, YAML::Node("odom"),
            "Fixed frame for sensor motion correction."),
    field("cmd_vel_in_topic", T::String, YAML::Node("cmd_vel_smoothed"),
            "Input command topic; passive subscription only."),
    field("cmd_vel_out_topic", T::String, YAML::Node("cmd_vel"),
            "Filtered command topic; passive subscription only."),
    field("state_topic", T::String, YAML::Node(""),
            "Empty disables upstream state publication."),
    field("transform_tolerance", T::Double, YAML::Node(0.1), "TF lookup tolerance in seconds."),
    field("source_timeout", T::Double, YAML::Node(2.0),
            "Sensor stamp timeout in seconds; zero disables timeout."),
    field("base_shift_correction", T::Boolean, YAML::Node(true),
            "Compensate robot motion between sensor and command times."),
    field("stop_pub_timeout", T::Double, YAML::Node(1.0),
            "Time after stopping before suppressing repeated zero output."),
    field("use_realtime_priority", T::Boolean, YAML::Node(false),
            "Request upstream realtime thread priority."),
    field("enable_stamped_cmd_vel", T::Boolean, YAML::Node(target != Distribution::Jazzy),
            "Select TwistStamped instead of Twist; inspect actual endpoints when connected."),
    field("polygons", T::Strings, required(), "Ordered zone identifiers."),
    field("observation_sources", T::Strings, required(), "Ordered sensor source identifiers.")};
  if (target != Distribution::Jazzy) {
    f.push_back(
        field("enabled", T::Boolean, YAML::Node(true), "Monitor enablement at configure time."));
    f.push_back(field("collision_points_marker_3d", T::Boolean, YAML::Node(false),
                      "Publish source points with height in diagnostic markers."));
  }
  if (target == Distribution::Rolling) {
    f.push_back(field("transform_staleness_threshold", T::Double, YAML::Node(1.0),
                      "Maximum age of latest transform in seconds."));
  }
  return f;
}
std::vector<Field> zoneFields(
  Distribution target, const YAML::Node & zone,
  const std::string & name)
{
  std::vector<Field> f{
    field("type", T::String, required(), "polygon, circle, or velocity_polygon."),
    field("action_type", T::String, required(), "stop, slowdown, limit, approach, or none."),
    field("enabled", T::Boolean, YAML::Node(true), "Enable this zone.", true),
    field("min_points", T::Integer, YAML::Node(4),
            "Minimum sensor readings in zone to trigger.", target != Distribution::Jazzy),
    field("visualize", T::Boolean, YAML::Node(false),
            "Enable actual upstream polygon publication."),
    field("polygon_pub_topic", T::String, YAML::Node(name),
            "PolygonStamped publication topic when visualize=true."),
    field("polygon_subscribe_transient_local", T::Boolean, YAML::Node(false),
            "Use transient local durability for dynamic geometry."),
    field("sources_names", T::Strings, required(),
            "Subset of observation_sources; omitted means all sources.")};
  if (target != Distribution::Jazzy) {
    f.push_back(field("trigger_consecutive_points", T::Integer, YAML::Node(1),
                      "Consecutive triggering cycles required.", true));
    f.push_back(field("release_consecutive_points", T::Integer, YAML::Node(1),
                      "Consecutive clear cycles required.", true));
  }
  const auto action = stringValue(zone, "action_type");
  if (action == "slowdown") {
    f.push_back(field("slowdown_ratio", T::Double, YAML::Node(0.5),
                      "Velocity multiplier, between zero and one."));
  } else if (action == "limit") {
    f.push_back(
        field("linear_limit", T::Double, YAML::Node(0.5), "Maximum translational speed in m/s."));
    f.push_back(
        field("angular_limit", T::Double, YAML::Node(0.5), "Maximum yaw speed in rad/s."));
  } else if (action == "approach") {
    f.push_back(field("time_before_collision", T::Double, YAML::Node(2.0),
                      "Projected time to collision in seconds."));
    f.push_back(field("simulation_time_step", T::Double, YAML::Node(0.1),
                      "Projection integration step in seconds."));
  }
  const auto type = stringValue(zone, "type");
  if (type == "velocity_polygon") {
    f.push_back(field("holonomic", T::Boolean, YAML::Node(false),
                      "Match linear magnitude and direction instead of signed X."));
    f.push_back(field("velocity_polygons", T::Strings, required(),
                      "First matching entry wins; last covering entry acts as fallback."));
  } else {
    if (type == "circle") {
      f.push_back(field("radius", T::Double, required(),
                        "Circle radius in metres, centered at base-frame origin."));
    } else {
      f.push_back(field("points", T::String, required(), "Static geometry string [[x,y], ...]."));
    }
    if (action == "approach" && type == "polygon") {
      f.push_back(field("footprint_topic", T::String,
                        YAML::Node("local_costmap/published_footprint"),
                        "Used only when static points are absent."));
    } else {
      f.push_back(field("polygon_sub_topic", T::String, required(),
                        "Dynamic PolygonStamped, or Float32 radius for circles; used only "
                        "without static geometry."));
    }
  }
  return f;
}
std::vector<Field> subPolygonFields(bool holonomic)
{
  std::vector<Field> f{
    field("points", T::String, required(), "Static geometry for this velocity range."),
    field("linear_min", T::Double, required(),
            "Inclusive minimum signed X or holonomic speed (m/s)."),
    field("linear_max", T::Double, required(),
            "Inclusive maximum signed X or holonomic speed (m/s)."),
    field("theta_min", T::Double, required(), "Inclusive minimum yaw velocity (rad/s)."),
    field("theta_max", T::Double, required(), "Inclusive maximum yaw velocity (rad/s).")};
  if (holonomic) {
    f.push_back(field("direction_start_angle", T::Double, YAML::Node(-std::acos(-1.0)),
                      "Inclusive start in radians; start > end wraps across ±pi."));
    f.push_back(field("direction_end_angle", T::Double, YAML::Node(std::acos(-1.0)),
                      "Inclusive end in radians; zero speed uses direction zero."));
  }
  return f;
}
std::vector<Field> sourceFields(Distribution target, const YAML::Node & source)
{
  std::vector<Field> f{
    field("type", T::String, YAML::Node("scan"), "scan, pointcloud, range, or polygon."),
    field("topic", T::String, YAML::Node("scan"),
            "Source topic, relative to the monitor namespace unless absolute."),
    field("enabled", T::Boolean, YAML::Node(true), "Enable sensor input.", true),
    field("source_timeout", T::Double, required(),
            "Inherited node timeout if omitted; zero disables timeout.")};
  const auto type = stringValue(source, "type", "scan");
  if (type == "pointcloud") {
    f.push_back(field("min_height", T::Double, YAML::Node(0.05), "Minimum point height (m).",
                      target != Distribution::Jazzy));
    f.push_back(field("max_height", T::Double, YAML::Node(0.5), "Maximum point height (m).",
                      target != Distribution::Jazzy));
    f.push_back(field("min_range", T::Double, YAML::Node(0.0), "Minimum sensor distance (m).",
                      target != Distribution::Jazzy));
    f.push_back(field("use_global_height", T::Boolean, YAML::Node(false),
                      "Filter height in odom frame instead of base frame.",
        target != Distribution::Jazzy));
    if (target != Distribution::Jazzy) {
      f.push_back(field("transport_type", T::String, YAML::Node("raw"),
                        "Upstream point_cloud_transport transport."));
    }
  } else if (type == "range") {
    f.push_back(field("obstacles_angle", T::Double, YAML::Node(std::acos(-1.0) / 180.0),
                      "Angular sampling increment in range cone (rad)."));
  } else if (type == "polygon") {
    f.push_back(field("sampling_distance", T::Double, YAML::Node(0.1),
                      "Distance between sampled polygon edge points (m)."));
  }
  if (target != Distribution::Jazzy) {
    f.push_back(field("exclusion_zones", T::Strings, YAML::Load("[]"),
                      "Native exclusion trees are preserved; use YAML for detailed editing."));
  }
  return f;
}
void applyDefaults(YAML::Node node, const std::vector<Field> & fields)
{
  for (const auto & f : fields) {
    if (!parameter(node, f.key) && f.default_value) {
      setParameter(node, f.key, f.default_value);
    }
  }
}
std::string sourceMessageType(const std::string & type)
{
  if (type == "scan") {
    return "sensor_msgs/msg/LaserScan";
  }
  if (type == "pointcloud") {
    return "sensor_msgs/msg/PointCloud2";
  }
  if (type == "range") {
    return "sensor_msgs/msg/Range";
  }
  if (type == "polygon") {
    return "geometry_msgs/msg/PolygonInstanceStamped";
  }
  return "";
}
}  // namespace nav2_collision_monitor_editor
