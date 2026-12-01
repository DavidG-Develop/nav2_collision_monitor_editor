# User guide

## Starting offline

Launch `editor.launch.py` or add all three plugins through RViz. The panel automatically
uses the sourced ROS distribution, with the build distribution as fallback. Node settings
contains base/odom frame and topic parameters. Select a native YAML section
when loading a full Nav2 file. Wildcards are retained as separate selectable sections;
implicit wildcard inheritance is not expanded or overwritten.

## Zones and viewport

Add a polygon, circle or velocity zone. The starting polygon is a documented editor
rectangle template, not an upstream geometry default. Add Range applies only to a velocity
zone. The tree selects the exact object whose properties/coordinates are edited. Up/down
buttons determine priority. Rename updates ordered identifier lists. Color and opacity
are persisted only in RViz configuration.

Choose a viewport mode, then select the Collision Monitor Editor tool in the RViz toolbar:

- Edit: click close to a vertex and drag. Ctrl-click near an edge inserts a vertex.
  Right-click near a vertex or press Delete removes it. Clicking a static polygon selects it.
- Create: left-click vertices; Enter or double-click commits; Escape discards.
- Move: click and drag the polygon. Rotate: drag around centroid or selected origin pivot.
- Circle: select Resize circle and release a click at the required radius from base origin.

The Zones tab has Properties, Geometry and Footprint detail tabs to fit narrow sidebars.
The coordinate table in Geometry edits metres immediately. Copy/paste uses paired native geometry
strings. The operation dropdown uses its X/Y input fields as described in each operation:
translate, rotate radians, scale, mirror, reverse, rectangle dimensions, regular polygon
radius/count, offset, hull, rectangle or enclosing circle. Every applied change is undoable.
Invalid geometry remains in the draft and produces visible errors; export blocks on errors.
Offsets that cannot be represented as one simple polygon leave the draft untouched.

Select any PolygonStamped footprint topic, overlay it, then copy it to the selected polygon
or velocity range. Manual geometry accepts `[[x,y],...]` or a positive radius. Footprints
are overlays; no robot footprint is published or changed.

## Observation sources and connected mode

Add scan, pointcloud, range or polygon sources. Topic dropdowns filter the discovered graph
by the actual upstream message type. Property tooltips describe default inheritance and
verified runtime callbacks, but the editor never writes parameters.

Select a discovered candidate or enter its fully qualified node name. Discovery probes
parameter names, rather than matching the node name. Read retrieves an editable snapshot;
a dirty draft requires explicit replacement confirmation. Read again after restart or
lifecycle reconfiguration. Draft/live differences never auto-merge into unsaved edits.

Live shows lifecycle and the last reported action/polygon. Monitor details contains command
samples, topics, and configuration differences.
Missing data stays unavailable. Latest velocity samples are not synchronized. Topic
remapping overrides accept roles input/output/state, zone:NAME and source:NAME. Clear a
topic value to restore the parameter-derived name. Footprint topic selection is independent.

## Validation and export

Validate reports Error, Warning and Information with parameter paths and suggestions.
Activate a result to navigate. Source graph timing/TF evidence is shown separately from
static validation. Warnings about overlaps are intentional: ordered ranges can overlap.
Export has full-file and selected-node scopes and asks explicitly before overwrite.
Unrelated nodes and unknown values survive. Comments/formatting/anchors do not.

Dotted ROS parameter keys in Collision Monitor sections are normalized into equivalent nested
parameter maps for editing. Duplicate/ambiguous keys, cyclic aliases, merge keys and multi-document
YAML are rejected explicitly. Ordinary aliases are expanded; their original syntax is not retained.

The actual demo monitor and lifecycle manager are scoped under /collision_editor_demo.
Custom demo parameter files must select /collision_editor_demo/collision_monitor (or an
appropriate wildcard), as the installed examples do.

## Lightweight defaults

The panel does not subscribe to sensor streams for status monitoring. Enable monitor
status subscriptions in Live when needed. The panel polls connection status once per second; detailed live
text is updated only while its tab is open. Validation runs when **Validate draft** is clicked
or before export, rather than continuously. After editing, run validation again.

Velocity preview evaluates one simulated velocity across the configured velocity zones.
The sampled coverage plot is hidden until **Show sampled coverage plot** is checked; exact
coverage analysis runs through validation. Changing preview velocity does not rebuild the
zone property editors.

The Editor Display defaults to outlines with polygon names at 4 Hz. Label objects are
reused between updates. **Labels** can be disabled; **Filled polygons** and **Live overlays**
can be enabled in its RViz properties. Live overlays also require live
subscriptions enabled in the panel. These options add processing and rendering work.

The panel follows the sourced `ROS_DISTRO` automatically, falling back to the distribution
used to build the plugin if that variable is unset. Old saved Target values are ignored;
there is no distribution selector. The core library retains its explicit target API.

## Compact zone editor

The main Zones tab lists configured zones and velocity sub-ranges. Select an entry and
click **Edit…**, or double-click it, to open its Properties, Geometry, and Footprint tabs
in a resizable nonmodal window. Zone parameter and geometry edits remain pending while the
viewport previews them. **Save changes** commits them as one local undoable edit; **Cancel**,
Escape, or closing the window discards pending zone changes. Edit the Name field and save
to rename the zone or range. The editing target remains fixed until Save/Cancel.

Use **More** for duplicate, delete, reordering, and adding velocity ranges. Renaming uses the Name field and Save changes inside
the zone editor. **Connection → Node settings…** holds node parameters, a zones/sources
navigation tree, session ID, and an Advanced YAML tab. **Connection details…** reveals full connection status
and omitted-parameter information. The short header also exposes full status in its tooltip.

Viewport dragging uses a separate transient preview and schedules redraws at up to 60 Hz,
subject to RViz's frame rate. Background redraw remains 4 Hz. Dragging does not serialize
or validate configuration, rebuild property editors, or add undo entries on each mouse move.
The visible coordinate table refreshes at up to 10 Hz; release commits one geometry edit.
Snapping still follows the saved Snap/Grid preferences in the zone editor's Geometry tab;
turn Snap off for continuous movement rather than grid steps.

## Topic-driven approach zones

An approach polygon without valid static `points` follows its configured `footprint_topic`.
The Footprint tab automatically shows that zone's topic; editing it changes the local
configuration. Its small PolygonStamped subscription is active independently of detailed
sensor monitoring. Different approach zones can use different topics. Relative names resolve
under the selected monitor's namespace.

The received footprint is transformed at its message stamp into the editor base frame and
shown as the approach zone in the viewport. The Geometry table shows those coordinates
read-only. Missing messages or TF are shown as waiting/TF status, rather than as an editable
empty polygon. Static approach points, when present, take precedence as in upstream Nav2.
The generic robot footprint overlay remains a separate preference.

Polygon labels compare each zone with the loaded node snapshot. Editing one zone marks that
zone modified; the panel header still reports whether the complete configuration differs.
These labels compare parameters with the last read, not with continuously reread node state.

## Dashed approach motion preview

All configured approach zones show dashed motion previews (enabled by default), regardless
of the selected editor zone. In
**Velocity**, **Show dashed approach motion** toggles the preview.
Choose simulated velocity (the global Vx/Vy/angular inputs) or live input velocity. The live
source requires monitoring enabled and a received input sample no older than one second;
otherwise the display reports waiting instead of substituting simulated data.

Dashed outlines show sampled future footprint poses. The footprint is translated and
rotated, never scaled. Straight-line displacement follows velocity times elapsed time.
The preview uses Nav2's `projectState` stepping, with each approach zone's
`time_before_collision` and `simulation_time_step`. Nav2's inclusive loop projects one step
before each check, so its last projected pose can extend by one step beyond the configured
horizon. The preview retains that endpoint and samples equally spaced elapsed times along
the discrete trajectory, interpolating the rigid pose within each integration step. The
footprint shape and size remain unchanged. These intermediate display poses are not
additional Nav2 collision checks, and this is not an exact continuous sweep.

At most four future poses are drawn per approach zone; the preview rejects more than
4096 integration steps or 512 footprint vertices. Stationary velocity adds no duplicate
outlines. The display does not test observation points or determine collision time and does
not reproduce action arbitration, braking, sensor processing, or actual monitor diagnostics.
No preview velocities or polygons are published.

Source: [Nav2 kinematics](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/src/kinematics.cpp)
and [approach checks](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/src/polygon.cpp).
The audited Jazzy, Lyrical, and main implementations use the same stepping equations.

Live diagnostics, parameter differences, and connection details preserve scroll position
and text selection when their content refreshes. With live monitoring disabled, the Live
tab explicitly reports that subscriptions are off.

New panels default to `/collision_monitor`. Saved node selections and discovery can override
that default. The **Zero all** button in **Velocity** resets all three simulated velocity
components and their sliders together. Live velocity subscriptions remain passive.

## Source editing, footprint preview, and export

Double-click an observation source, or select it and click **Edit…**, to open its parameters.
The topic property is an editable dropdown filtered by the source's ROS message type. Custom
or undiscovered names remain valid entries; refresh discovery without clearing the current
value. Source renaming starts with empty text and a dimmed placeholder.

Node settings separates **Parameters**, **Zones and sources**, and **Advanced YAML**. The
configuration tree follows the ordered zone/source lists. Double-click a tree entry or a
parameter to open the corresponding editor. Raw list parameters are not duplicated in the
node property table. Zone **Observation sources** checkboxes edit Nav2's `sources_names`
subset; the node's `observation_sources` list still defines the available sources.

The Footprint tab includes a 2D preview, labeled with its coordinate frame. Explicit topic
and manual footprint overlays are also shown in RViz independently of Live overlays.
Coordinates/numeric parameters use compact display formatting; tooltips and Advanced YAML
retain the stored precision. Export offers optional numeric cleaning, described below.

Checks shows errors and warnings first, with informational messages hidden unless requested.
Errors retain their severity. Exporting an unfinished configuration offers **Save** or
**Cancel**, rather than blocking export. Saving does not imply the configuration can be used
by Nav2; review validation before deploying it.

## Saving observation-source edits

**+ Source** opens the observation-source editor directly. Choose the type inside its
properties. **Save changes** adds or updates the source in the local configuration as one
undoable edit, including source renaming and zone source references. **Cancel**, Escape,
or the window close button discards pending source edits. Saving here does not apply
parameters to a running node; use the normal export/deployment workflow.

## Interpreting live state and clocks

Live reports the last received CollisionMonitorState transition. It is not a continuous
heartbeat: subscribing after a transition may leave the action unknown until a subsequent
transition. Collision Monitor processes observations on incoming velocity commands; obstacles
alone do not initiate processing. Monitor details shows resolved input/output/state topics and
matching publisher counts to distinguish missing commands from missing state reports.

The optional ROS interface sensor diagnostics API (not used by the panel's Live view)
evaluates timestamp age using the monitor's `use_sim_time` setting from the read
configuration. Simulation mode subscribes passively to `/clock` through the editor callback
group, without changing RViz parameters. Until that clock is received, timestamp/timeout
checks are unavailable rather than incorrectly comparing simulation stamps against wall time.
Receipt age and frequency remain steady-clock editor diagnostics. A timeout label does not
establish that the source passed Collision Monitor's internal transforms and filtering.

When a velocity topic advertises both Twist and TwistStamped, the editor selects the type
of the chosen monitor's actual publisher/subscriber endpoint where available. Other message
types on that topic are still reported as a mixed-type condition. This does not fix a robot's
command routing configuration or publish replacement commands.

## Status-only Live tab

The main Live tab shows only the lifecycle and the last action/polygon received in a
CollisionMonitorState message. It does not show independent sensor timing, TF, or point
containment diagnostics. The panel does not subscribe to sensor streams for this view.
Footprint subscriptions required for editing/visualization remain separate.

**Monitor details…** contains velocity/topic information, parameter differences, and topic
overrides. The monitor reports one chosen action and responsible polygon/reason; it does
not expose a list of every simultaneously matching zone. No state message means unknown,
not that all zones are clear. A cached transition remains labeled as the last report.

## Export scope, default values, and numeric formatting

Export offers **Full selected node configuration**, **Changes only since last import/read**,
and **Complete imported parameter file**. Complete-file export is available when other nodes
are loaded. Reading a node cannot recover its original complete YAML file.

Explicit values equal to defaults are included by default, including `odom_frame_id`.
Uncheck **Include explicit values that equal Nav2 defaults** to omit verified defaults.
Missing defaults are never inserted. **Include ROS qos_overrides settings** independently
controls the selected node's `qos_overrides` namespace; zone subscription settings remain.
Numeric cleaning is enabled by default for known numbers (12 significant digits).
Unknown parameters and unrelated nodes are preserved.

Changes-only export creates a native ROS parameter YAML overlay against the last import or
node read. Arrays are replaced as whole values. Changed values equal to defaults remain
explicit. The baseline persists with RViz settings; exporting does not advance it.
Overlays cannot delete earlier parameters: removals are reported, and a full-node export
is recommended when only removals remain. Use overlays after the original parameter file
in your normal launch workflow; exporting never changes the running node.

Source and zone editor windows start at a larger, font-aware size, capped to the available
screen. Resizing is remembered while that editor instance remains open in RViz.
