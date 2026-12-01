# Velocity polygons

The audited upstream source is linked with exact revisions in compatibility.md.
The evaluator models selection only, not obstacle processing or projected collision times.

For nonholonomic robots, the linear value is signed Vx. Vy is ignored. Angular Z must lie
in [theta_min,theta_max]. Holonomic robots instead use speed hypot(Vx,Vy), and direction
atan2(Vy,Vx); at zero magnitude direction is 0. Bounds are inclusive. Direction start > end
matches directions >= start OR <= end, wrapping across ±pi. These angles are radians.

Ordered `velocity_polygons` names define priority. Every match is shown, but only the first
is selected. There is no interpolation. A fallback is simply a final sufficiently broad
entry; upstream has no fallback flag. The panel's last-entry diagnostic is relative to the
configured envelope and does not assert universal coverage.

Use `config/examples/differential.yaml` to explore Forward, Reverse, Rotation and Fallback.
Use the holonomic example to inspect direction sectors, including a reverse sector crossing
±pi. In the Velocity Preview tab, choose a preset or adjust Vx/Vy/angular sliders. All
inputs and presets remain available regardless of the selected zone. The simulated velocity
is shared by all velocity zones, each evaluated with its own holonomic setting; nonholonomic
zones ignore Vy. Results list each velocity zone. Select a velocity zone to inspect its
coverage plot, and click the plot to set a preview velocity.
The holonomic plot shows speed vs angular velocity at a selected direction slice.

Coverage diagnostics partition the finite envelope at every range boundary and test
boundaries plus intervening cells. Holonomic coverage also partitions direction. This
catches narrow gaps that a uniform rendering grid can miss. The plot itself is sampled,
so use validation diagnostics to assess coverage. Shadowed means matched somewhere but
never selected within this envelope; unreachable means never matched within the envelope.
Overlap is informational, not automatically an error. No-match behavior is versioned:
Jazzy retains the previous shape; audited Lyrical/main clear it. Without an earlier match
Jazzy starts with no shape. Reset/editing a configuration resets simulated history.

Bounds have no upstream defaults. New ranges explicitly use the chosen editor envelope as
a starting template. Validate them for your robot and deploy through your launch workflow.
The preview cannot publish command velocities.
