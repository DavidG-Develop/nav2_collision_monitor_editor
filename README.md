# Nav2 Collision Monitor Editor

Native RViz2 panel, display and viewport tool for editing Nav2 Collision Monitor
parameters, previewing ordered velocity polygons, and passively inspecting a running
monitor. Apache 2.0. No Nav2 fork, custom messages, web UI, or simulator required.

**Development release:** local verification is recorded in [compatibility](docs/compatibility.md).
Jazzy, Lyrical and Rolling are the target distributions; CI configuration alone is not
verification. Replace example maintainer metadata and the repository URL before release.

## Features

- Offline draft editing of polygon, origin-centered circle and velocity_polygon zones.
- Stop, slowdown, limit, approach and none actions with target-specific property tables.
- Coordinate table and RViz drawing/dragging, vertex insertion/removal, move and rotate.
- Rectangle/regular polygon creation, scaling, mirroring, reversing, clipboard geometry,
  Boost.Geometry offsets, convex hulls, bounding rectangles and enclosing circles.
- Snapshot undo/redo; action colors and opacity are editor preferences, not Nav2 parameters.
- Velocity sliders/numeric inputs, holonomic direction slices, interactive coverage plot,
  inclusive bounds, first-match priority, overlap/shadow/gap diagnostics and no-match state.
- Native ROS YAML import/export with multiple node selection, namespaces, wildcard sections,
  unknown values and unrelated nodes retained. Atomic writes require overwrite confirmation.
- Parameter-interface discovery of arbitrarily named/namespaced monitors, asynchronous
  reads, live/draft diff, lifecycle state, actual state and Twist/TwistStamped monitoring.
- Source topic discovery, receipt frequency/age, header age, endpoint QoS and latest TF checks.
- PolygonStamped robot footprint overlay and copy into draft geometry.
- Independent panel sessions with explicit Display/Tool binding; RViz save/load support.

## Screenshots

Captured from an actual Jazzy/Qt5 RViz session under Xvfb (offline example):

![Jazzy RViz Collision Monitor Editor](docs/screenshots/jazzy-rviz.png)

See `docs/verification.md` for run evidence. No Lyrical or Rolling screenshot is claimed.

## Dependencies and installation

ROS 2 RViz, pluginlib, rclcpp/components, standard sensor/geometry/lifecycle interfaces,
nav2_msgs, yaml-cpp and Boost headers. Link Qt to the installed RViz ABI: Qt5 on Jazzy,
Qt5/6 as exported by Lyrical RViz, Qt6 on current Rolling. Inherited exported target
requirements select C++20 when required; the independent core needs C++17.

```bash
cd ~/ros2_ws/src
git clone <repository-url> nav2_collision_monitor_editor
cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to nav2_collision_monitor_editor \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test --packages-select nav2_collision_monitor_editor
colcon test-result --verbose
source install/setup.bash
```

Only the editor package's tests are hardware independent. Nav2 binaries are used by the
optional demo; the GUI itself does not link Collision Monitor internals.

## Launch and RViz integration

```bash
ros2 launch nav2_collision_monitor_editor editor.launch.py
ros2 launch nav2_collision_monitor_editor demo.launch.py
# Optional actual monitor and explicitly isolated synthetic velocity commands:
ros2 launch nav2_collision_monitor_editor demo.launch.py \
  run_monitor:=true publish_demo_velocity:=true
```

`editor.launch.py` starts only RViz with an editable example draft. No robot or Nav2
node is required. `demo.launch.py` adds static TF, synthetic scan and robot footprint.
The optional monitor and lifecycle manager are namespaced under `/collision_editor_demo`.
The monitor consumes `/collision_editor_demo/input` and publishes
`/collision_editor_demo/filtered`; the demo never targets a robot's cmd_vel.
Synthetic velocity is off by default. Stop the launch with Ctrl-C.

In an existing RViz session:

1. Panels → Add New Panel → `nav2_collision_monitor_editor/EditorPanel`.
2. Displays → Add → `nav2_collision_monitor_editor/EditorDisplay`.
3. Tools toolbar → `+` → `nav2_collision_monitor_editor/EditorTool`.
4. For multiple panels, copy each panel's session ID to its Display and Tool Session
   property. Empty binding works only with exactly one panel.
5. Set the draft `base_frame_id` and ensure TF to the RViz fixed frame is available.

## Editing and deployment workflow

Import native YAML or add zones and sources. The panel automatically uses your sourced
ROS distribution (with the build distribution as fallback). The Zones tab edits the selected parent or velocity
range; use Connection for node-level parameters. Italic property values are inherited
upstream defaults, not explicit draft entries. Geometry operations act only when invoked.
Invalid geometry remains visible and is never automatically repaired.

Run Validate and activate an issue to navigate to its property. Fix errors, review warnings,
then Export either the whole updated file or the selected node with its namespace.
Deploy the file using your normal launch/configuration process. RViz save/load persists
the draft and preferences and never applies parameters to the monitor.

Connected: select a discovered node or enter a fully qualified name such as
`/robot1/navigation/custom_monitor`, select it, then Read Configuration From Running Node.
The result replaces a dirty draft only after confirmation. The Live Monitor tab shows the
read snapshot/draft differences and actual passive subscriptions. Use topic overrides for
ROS remappings that cannot be inferred from stored parameter values.

```yaml
robot1:
  navigation:
    custom_monitor:
      ros__parameters:
        base_frame_id: chassis
        cmd_vel_in_topic: safety_input
        cmd_vel_out_topic: filtered_velocity
        polygons: [StopZone]
        StopZone:
          type: polygon
          action_type: stop
          points: "[[0.5,0.3],[0.5,-0.3],[-0.4,-0.3],[-0.4,0.3]]"
          min_points: 4
        observation_sources: [laser]
        laser:
          type: scan
          topic: /robot1/front_scan
```

## Velocity polygons

Create a velocity_polygon zone, then add/reorder ranges. Set explicit `linear_min/max`
and `theta_min/max` for each. Generated ranges use the editor envelope as a **template**;
these bounds are not upstream defaults. The first match wins, including shared boundaries.
A fallback is an ordinary last range covering the expected envelope. No interpolation or
velocity command publication occurs in the preview.

Nonholonomic matching uses signed Vx and ignores Vy. Holonomic matching uses hypot(Vx,Vy)
and atan2(Vy,Vx), with direction zero at rest. Start > end wraps through ±pi. The current
Jazzy snapshot retains the previous polygon on no match; audited Lyrical/main clear it.
Coverage diagnostics are about the user-selected finite envelope, not every possible
velocity. See [velocity tutorial](docs/velocity_polygons.md).

## Limitations and safety

This editor is a development/configuration aid, not a certified safety system. Successful
validation and a green build do not establish robot safety. The connected editor contains
no parameter-write, lifecycle-transition or velocity-publisher interface. Do not rely on
its UI for protective stops. Confirm behavior through your deployment and robot validation.

- All three audited upstream static parsers require **four** vertices; triangles fail
  target compatibility validation despite the general geometry engine accepting them.
- YAML comments, original formatting, anchors and merged-key semantics are not preserved.
  Launch substitutions remain unresolved. Multi-document YAML is rejected explicitly.
- Native YAML cannot encode ROS byte arrays or retain the declared type of an empty array.
  Byte-array reads are rejected explicitly; do not infer empty-array types from an export.
- Filled rendering is bounded to 512 vertices; larger polygons retain their outlines.
- Snapshot parameter reads are bounded and batched; they are not an atomic upstream
  transaction. Re-read after lifecycle changes. Uninitialized parameters remain absent.
- Remappings must be supplied as monitor topic overrides when parameters differ from graph
  endpoints. Live input/output comparisons use latest samples, not synchronized commands.
- State messages have no timestamp: displayed state age is time since receipt. A quiet
  state topic does not imply disconnection; state publication can be change-triggered.
- Detailed exclusion-zone service editing is not implemented; native trees are retained
  and can be edited in Connection's parameter YAML.
- Large sensor payloads are not duplicated into the editor: use native RViz LaserScan,
  PointCloud2 and MarkerArray displays. The demo includes a raw scan display. Editor source
  timing/TF checks are independent diagnostics, not exact internal sensor reconstruction.
- Polygon offsets that vanish, split or develop holes are rejected without changing the
  draft. Circle centers cannot be moved because upstream provides no center parameter.
- See [verification and remaining work](docs/verification.md) before treating this as a
  release candidate. Lyrical and Rolling need actual CI build/runtime evidence.

## Documentation and contributing

[Architecture](docs/architecture.md) · [Compatibility](docs/compatibility.md) ·
[User guide](docs/user_guide.md) · [Velocity polygons](docs/velocity_polygons.md) ·
[Development](docs/development.md) · [Contributing](CONTRIBUTING.md)

Keep upstream behavior fixtures and the compatibility audit current. Report the ROS/RViz
versions, namespace, native YAML and observed behavior. Avoid robot-specific assumptions.
Do not publish robot command topics from editor code or hide Rolling failures.

Licensed under [Apache License 2.0](LICENSE). Existing repository license is retained.
