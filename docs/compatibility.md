# Compatibility audit

Source inspection: 2026-11-28. Exact revisions: [upstream_revisions.txt](upstream_revisions.txt).
Branches move; this is a snapshot, not a guarantee about every binary release.
No distribution is marked verified until its build, tests and plugin loading run.

| Capability | Jazzy | Lyrical | Rolling (Nav2 main) |
|---|---|---|---|
| Zone types | polygon, circle, velocity_polygon | same | same |
| Actions | none, stop, slowdown, limit, approach | same | same |
| Sources | scan, pointcloud, range, polygon | same | same |
| Static polygon minimum | **4** vertices in parser | **4** | **4** |
| Velocity bounds | inclusive, signed X for nonholonomic | same | same |
| Holonomic selection | hypot(X,Y), atan2(Y,X); rest direction 0 | same | same |
| Wrapped direction | start > end means OR across ±pi | same | same |
| Selection priority | first matching entry | same | same |
| No matching velocity | retain previous geometry; initially empty | clear geometry | clear geometry |
| Fallback | ordinary last entry with covering bounds | same | same |
| Zone runtime callbacks | enabled | enabled, min_points, trigger/release_consecutive_points | same |
| Source runtime callbacks | enabled | enabled; pointcloud min/max_height, min_range, use_global_height also have callbacks | same |
| Node enabled | toggle service (not a general parameter callback) | enabled parameter at configure | same |
| Additional zone fields | deprecated max_points | trigger/release_consecutive_points (1) | same |
| Additional source fields | none | pointcloud transport_type=raw, exclusion_zones | same; transform_staleness_threshold=1.0 |
| Velocity default interface | Twist; enable_stamped_cmd_vel optional | stamped default via Nav2 common | stamped default via Nav2 common |
| State interface | nav2_msgs/CollisionMonitorState | same | same |
| State fields | uint8 action_type, string polygon_name (no header) | same | same |
| Zone publication | geometry_msgs/PolygonStamped; only visualize=true | same | same |
| Diagnostic markers | ~/collision_points_marker, MarkerArray | plus ~/triggering_points | same |
| Sensor QoS | SensorDataQoS, best effort/volatile | Nav2 SensorDataQoS | same |
| Polygon subscription | SystemDefaultsQoS, optional transient local | Nav2 polygon QoS | same |
| RViz Qt | Qt5 | Qt6 if available, otherwise Qt5 in audited source | Qt6 >=6.4 |
| C++ | 17 | inherited RViz requirements | 20 through RViz exported target |
| Local verification | build, 43 gtests, lint, RViz initialization, actual demo passed | not run locally | not run locally |

## Parameter schema and defaults

All: base_frame_id=base_footprint, odom_frame_id=odom, cmd_vel_in_topic=cmd_vel_smoothed,
cmd_vel_out_topic=cmd_vel, state_topic="", transform_tolerance=0.1, source_timeout=2.0,
base_shift_correction=true, stop_pub_timeout=1.0, use_realtime_priority=false;
polygons and observation_sources are required string arrays. These are upstream defaults,
not robot assumptions: the editor exposes every value for editing.

Zone type and action_type are required. enabled=true, min_points=4, visualize=false,
polygon_pub_topic defaults to zone name when visualize=true,
polygon_subscribe_transient_local=false, sources_names defaults to observation_sources.
Slowdown: slowdown_ratio=0.5. Limit: linear_limit=0.5, angular_limit=0.5.
Approach: time_before_collision=2.0, simulation_time_step=0.1.
Static points are strings containing paired coordinates. Absent polygon points select
polygon_sub_topic for non-approach, or footprint_topic=local_costmap/published_footprint
for approach. Circle radius has no default; absent radius uses Float32 polygon_sub_topic
(non-approach). Circles are centered at the base-frame origin. No invented center parameter.
Velocity zones: holonomic=false; velocity_polygons is a required ordered string array.
Each entry requires points, linear_min/max, theta_min/max; direction_start/end_angle
are -pi/pi for holonomic selection. No special fallback parameter exists.

Sources: type=scan, topic=scan, enabled=true, source_timeout inherits node value.
Pointcloud: min_height=0.05, max_height=0.5, min_range=0.0, use_global_height=false.
Range: obstacles_angle=pi/180. Polygon source: sampling_distance=0.1;
message is geometry_msgs/PolygonInstanceStamped (not PolygonStamped).
Lyrical/main source exclusions are preserved as native parameter trees; their specialized
interactive service editing is outside the initial editor scope.

All parameters without verified internal callbacks require lifecycle reconfiguration or
restart through the user's deployment workflow, even if set_parameters reports success.
The editor deliberately has no parameter-write client or lifecycle-transition client.
Runtime node capabilities and topic endpoint types are kept distinct from target selection.

## Build approach

First find rviz_common, then inspect its exported link interface for Qt5::Widgets or
Qt6::Widgets. Find and link that exact Qt major. Never independently prefer installed Qt6.
AUTOMOC and explicit Q_SIGNALS/Q_EMIT follow the maintained rviz_visual_tools approach.
QT_NO_KEYWORDS is not global: older installed RViz rendering headers use public slots.
Use only shared Panel/Tool/Display APIs; avoid overriding distribution-changing update
signatures by scheduling rendering with a GUI QTimer. ROS dependencies use exported CMake
targets, including inherited C++20 requirements on new RViz.

## Source references

- https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_collision_monitor
- https://github.com/ros-navigation/navigation2/tree/lyrical/nav2_collision_monitor
- https://github.com/ros-navigation/navigation2/tree/main/nav2_collision_monitor
- https://github.com/ros2/rviz (jazzy, lyrical, rolling)
- https://github.com/PickNikRobotics/rviz_visual_tools/tree/ros2
- https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/
- https://docs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/
- https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/

The live fetched source supersedes cached documentation. In particular, all three
static parsers require four vertices, and current Lyrical/main clear unmatched velocity
geometry. Upstream state messages have no timestamp; editor receipt age is labeled as such.
