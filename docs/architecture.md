# Architecture

`editor_core` is Qt/ROS independent: native YAML document with deep-copy semantics,
central schema/defaults/capabilities, geometry, selection/coverage and validation. The
YAML tree is authoritative, avoiding destructive conversion into a partial fixed schema.
Only touched parameters change. Quoted scalars use type-aware emission to retain ROS types.
Export uses a same-directory temporary file, fsync and atomic rename; creation without
overwrite uses link with EEXIST semantics.

`editor_ros` has no publishing or mutation APIs. It reuses RViz's raw node and creates a
mutually exclusive callback group with automatic executor association disabled. A private
SingleThreadedExecutor executes only that group in a joined thread. GUI commands and a
bounded snapshot mailbox are synchronized. All ROS callbacks remain on the worker; the
GUI polls the mailbox. Parameter calls are asynchronous, batched by 128, bounded to 8192
names and timed out after three seconds; timed-out requests are removed. A connection
generation suppresses old responses. No GUI callback waits for a ROS service.

`EditorSession` is a QObject child of its DisplayContext with explicit ID. There is no
process-global editor registry. Each panel owns one session; displays/tools resolve only
within that context. Blank binding succeeds only for one session. Snapshot QUndoCommands
retain at most 100 draft versions. Live data, editor-only colors, geometry previews and
target configuration are separate. QPointer prevents callbacks using removed sessions.

The panel coordinates focused ParameterTable, GeometryWidget, VelocityWidget and
CoveragePlot widgets. Panel refresh is deferred to the next Qt event loop to avoid deleting
an active item editor inside its signal callback. ROS snapshots update only monitoring
widgets, preventing periodic graph activity from clobbering the current field edit.

The Display creates instance-specific OGRE material/manual geometry and labels, clears
resources on disable/removal and transforms geometry through FrameManager. The Tool
intersects a mouse ray with the transformed base XY plane. It uses an uncommitted preview
while drawing/dragging and records a single undo entry when complete. Escape discards it.
Missing TF suppresses drawing/editing and produces a status message.

The demo is a registered rclcpp component with an executable wrapper. The optional actual
monitor and lifecycle manager belong only to the explicitly launched demo.
