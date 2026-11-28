# Development

Read the repository/workspace instructions, compatibility audit and upstream revisions.
Public package metadata intentionally uses an example address until the owner supplies it.
No upstream Nav2 source is vendored or modified.

Build from a sourced ROS installation, then run colcon test and colcon test-result after
every build. Core gtests need no ROS graph. ROS tests create isolated namespaced mock nodes
and join every executor. Pluginlib tests repeatedly construct/destroy all plugin classes
under offscreen Qt. For real OGRE initialization:

```bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python3 \
  src/nav2_collision_monitor_editor/test/rviz_smoke.py
```

CI uses official ROS image tags with their correct platform: Jazzy Noble, Lyrical Resolute,
Rolling Resolute as checked on 2026-11-28. A missing Nav2 binary triggers an upstream source
download and rosdep installation. Matrix jobs fail independently; Rolling is never allowed
to fail silently. Dependency/image failures happen in named infrastructure steps, separate
from compilation/testing. Upload logs with failed job reports.

The isolated actual-monitor integration demo can also be checked with:

```bash
ROS_DOMAIN_ID=89 LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python3 \
  src/nav2_collision_monitor_editor/test/demo_smoke.py
```

The installed RViz link interface determines Qt ABI. Do not use a global find Qt6-first
probe. Keep business logic independent of Qt. Use Qt's Q_SIGNALS/Q_EMIT spelling; older
RViz rendering headers still require the Qt slots keyword, so QT_NO_KEYWORDS cannot be
set globally against those headers. Avoid overriding changing RViz update time signatures.

Lint includes cpplint, cppcheck, uncrustify, XML schema, CMake and Python checks. Source
license headers are omitted as required by workspace instructions; only the cpplint
copyright filter and ament copyright-header check are excluded. The Apache license is
included and installed. CI enables the cppcheck version that ament otherwise skips for
performance reasons. Do not treat an infrastructure skip as a static analysis pass.

Before release: fill owner/repository metadata, run the full matrix and interactive manual
editing on each supported RViz/Qt ABI, inspect exported YAML with real Nav2, capture genuine
screenshots, and review the limitations in verification.md. Registry inclusion is a later
upstream review; it is not claimed by this repository.
