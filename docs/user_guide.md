# User guide

## Starting offline

Launch `editor.launch.py` or add all three plugins through RViz. Set the target distribution
in the panel dropdown. Connection contains base/odom frame and topic parameters; it does
not assume your runtime distro is the configuration target. Select a native YAML section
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

Live Monitor shows lifecycle, state, triggered zone, command samples and source timings.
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
