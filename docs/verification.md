# Verification record and release gates

Executed locally on 2026-11-28, Ubuntu 24.04.5 amd64, ROS Jazzy, RViz 14.1.24,
Qt 5.15.13, installed Nav2 Collision Monitor 1.3.14. Source audit revisions are
recorded separately in upstream_revisions.txt; branch HEAD is not the installed binary.

## Completed checks

- Final affected-package colcon build passed with symlink installation and compile commands
  enabled (RelWithDebInfo). No compiler warnings in the final build log.
- Final colcon test and colcon test-result: **138 reported checks, 0 errors, 0 failures,
  0 skipped**. This includes 34 core gtest cases, seven ROS/interface cases, two plugin/UI
  cases and the ament lint suites (ten CTest entries in total).
- cppcheck actually ran with AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1, rather than relying on
  ament's default skip for this installed cppcheck version. cpplint, uncrustify, XML schema,
  CMake, flake8 and pep257 checks passed. Source copyright-header checks are excluded per
  workspace instructions; the Apache LICENSE is retained and installed.
- The real RViz process initialized OGRE/OpenGL and all configured plugins under Xvfb,
  survived the bounded smoke interval and shut down. Pluginlib tests also repeatedly loaded
  and destroyed all three classes, exercised a coordinate edit/undo, polygon/circle/source creation with draft validation and
  independent session histories.
- An independent downstream CMake consumer configured, linked all four installed library
  targets and ran successfully.
- Namespaced actual Nav2 demo reached active lifecycle state. The final run observed 48
  LaserScan messages, 48 PolygonStamped footprints, 15 TwistStamped filtered outputs and
  two actual CollisionMonitorState messages. Every demo child exited cleanly after shutdown.
  These counts are observations from one bounded run, not performance measurements.
- ROS tests cover namespaced discovery/read, Twist and TwistStamped/state subscriptions,
  actual node disappearance/restart, missing services, partial responses, three-second
  request timeout and shutdown. Exported scalar/array types are checked using ROS's own
  parameter YAML parser, including numeric-looking strings and integral-valued doubles.
- A genuine offline Jazzy RViz screenshot is in screenshots/jazzy-rviz.png. No fabricated
  screenshot, CI badge or cross-distribution execution result is provided.

Reproduction:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/nav2_collision_monitor_editor \
  --packages-select nav2_collision_monitor_editor --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
ROS_DOMAIN_ID=87 AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 \
  colcon test --base-paths src/nav2_collision_monitor_editor \
  --packages-select nav2_collision_monitor_editor --return-code-on-test-failure
colcon test-result --verbose
ROS_DOMAIN_ID=88 LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python3 \
  src/nav2_collision_monitor_editor/test/rviz_smoke.py
ROS_DOMAIN_ID=89 LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python3 \
  src/nav2_collision_monitor_editor/test/demo_smoke.py
```

## Unverified release gates

Lyrical/Qt6/Rolling runtimes are unavailable locally. The official-image CI matrix is
configured with Jazzy Noble and Lyrical/Rolling Resolute, but GitHub Actions was not run in
this session. **The full three-distribution release acceptance criteria are not complete.**
Source inspection is not a substitute for those builds and runtime checks.

Remaining release work: owner maintainer/repository metadata (owner will add), verified
Lyrical/Rolling CI and plugin initialization, comprehensive interactive mouse/keyboard/TF
editing and theme/stress QA on both Qt ABIs, and external code review before registry
submission. The screenshot and GUI unit tests do not establish full interactive acceptance.

## Deliberate limitations

- Detailed source exclusion-zone service editing is omitted; native parameter trees remain
  editable in the parameter YAML. No live application or lifecycle-transition API is offered.
- Sensor rendering uses native RViz LaserScan/PointCloud2/MarkerArray displays. The editor
  does not reproduce or claim equivalence to Collision Monitor's internal sensor pipeline.
- Snapshot reads are batched, not atomic; subscriptions are refreshed on explicit read or
  topic override changes. Re-read if velocity endpoints appear after the initial read.
- YAML merge keys, duplicate keys, cycles and multiple documents are rejected. Comments,
  formatting and alias notation are not preserved. Quoted scalar types and unrelated values
  are preserved. Collision Monitor dotted parameter keys are normalized to nested maps.
- ROS native YAML cannot represent byte arrays or distinguish the declared types of empty
  arrays. Byte-array reads are rejected rather than silently converted. Empty-array type
  inference requires the deployed node schema.
- Coverage analysis is bounded to 64 ranges and two million partition probes; larger
  configurations receive an explicit analysis warning. Holonomic plotting uses direction
  slices. The coverage plot is sampled; validation examines interval boundaries/cells.
- Filled rendering is bounded to 512 vertices; larger polygons retain outlines. Non-finite
  or unrenderable coordinates are hidden with an error while the draft stays editable.
- Offset results that vanish/split/have holes leave the draft unchanged. Circle centers
  cannot be moved: upstream circles are centered at the configured base-frame origin.
- Latest live command samples are not synchronized, and state receipt age is not a Nav2
  timestamp. Missing data is unavailable, never simulated as actual runtime state.

Passing these software checks is not evidence of robot hardware safety.
