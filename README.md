# Nav2 Collision Monitor Editor

RViz2 panel, display and viewport tool for configuring Nav2 Collision Monitor.
Create and edit zones, preview velocity polygons, read a running monitor and export
native ROS parameter YAML. No simulator, Nav2 fork or custom messages required.

![Collision Monitor Editor in RViz2](docs/screenshots/jazzy-rviz.png)

*Velocity polygon selection and dashed approach motion preview in RViz2.*

## Distribution support

| ROS 2 | CI |
|---|---|
| Jazzy | [![Jazzy](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-jazzy.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-jazzy.yaml) |
| Lyrical | [![Lyrical](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-lyrical.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-lyrical.yaml) |
| Rolling | [![Rolling](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-rolling.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_collision_monitor_editor/actions/workflows/ros2-rolling.yaml) |

Qt is selected from the installed RViz version. The core uses C++17; newer RViz
requirements are inherited automatically.

## Installation

```bash
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to nav2_collision_monitor_editor
source install/setup.bash
```

## Usage

Start RViz with the editor (works offline or alongside a running Nav2 stack):

```bash
ros2 launch nav2_collision_monitor_editor editor.launch.py
```

Or add the plugins to an existing RViz session:

- **Panels → Add New Panel:** `nav2_collision_monitor_editor/EditorPanel`
- **Displays → Add:** `nav2_collision_monitor_editor/EditorDisplay`
- **Tools → +:** `nav2_collision_monitor_editor/EditorTool`

The editor starts with an empty draft on every launch. RViz settings save panel
preferences and connections; configurations and manual footprints are never stored
or restored there. Use **Export** to save your work, then **Import** to reopen it.
Choose how to load your configuration:

- **From a file:** click **Import**, select your Collision Monitor YAML or full
  `nav2_params.yaml`, then select the monitor configuration if the file contains several.
  This works offline; Nav2 does not need to be running.
- **From a running node:** open **Connection**, refresh discovery, select your monitor
  (for example `/nav/collision_monitor`), then click **Read Configuration From Running Node**.
  You can also enter its fully qualified name manually. The editor must share the robot's
  ROS discovery environment, including `ROS_DOMAIN_ID`.
- **From scratch:** add zones and observation sources directly.

Both file import and node reading create a local editable draft. Changes stay local;
editing a running node's configuration does not apply them to that node.

Double-click a zone/source to edit its settings, then use **Save changes** or **Cancel**.
Edit geometry in the
viewport or coordinate table; undo/redo is available. Offline, set RViz's **Fixed Frame**
to the configuration's `base_frame_id`; matching frames need no TF. Other fixed frames
require TF to the configured base frame. For multiple panels, bind each Display
and Tool to its panel's session ID, available in node settings.

**Velocity** previews ordered velocity polygons and approach motion without publishing
commands. The first matching velocity range wins; use coverage analysis to find gaps
and overlaps. **Zero all** resets the simulated velocity.

**Live** shows the
monitor's last reported action and polygon; details contain velocities, topics and
configuration differences. State reports are transition-based during command processing,
so a quiet topic does not mean no zones match. Topic overrides support remapped interfaces.

**Footprint** overlays the robot outline beside your zones. It automatically uses the
selected monitor's local costmap `published_footprint`, or accepts another topic, a
costmap YAML file, manual points or a radius. A full Nav2 YAML import also loads its
local costmap footprint when unambiguous. File/manual outlines show the configured
shape before costmap padding and are drawn locally without publishing to ROS.
Offline approach zones reuse this outline for preview; their configured footprint
topics stay unchanged.

## Export

Validate the draft, then export:

- **Full selected node configuration**
- **Changes only since last import/read**, as a parameter YAML overlay
- **Complete imported parameter file**, preserving other nodes

Explicit default-valued settings are retained by default. Checkboxes control default
omission, ROS `qos_overrides` inclusion and numeric cleaning. Unknown parameters are
preserved. Changes-only overlays cannot delete earlier parameters; removals are reported.
YAML comments, formatting and anchors are not preserved. Export never applies changes
to the running monitor; deploy through your normal launch/configuration workflow.

## Contributions

Include regression tests, reproduction steps and the distributions actually tested.
Use native parameter YAML, preserve unknown values and keep editor connections passive.
Licensed under [Apache 2.0](LICENSE).
