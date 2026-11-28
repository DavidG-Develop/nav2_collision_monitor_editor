# Contributing

Keep changes small and include upstream-behavior regression fixtures for schema, geometry
or selection changes. Follow ROS C++17 conventions and the workspace AGENTS.md instructions.
Do not add robot-specific namespaces, frame or topic assumptions. Never add a command
publisher to editor code or silently mutate a running monitor. Demo publishers must remain
isolated and opt-in for synthetic velocity.

Run colcon build, colcon test, colcon test-result, lint and the real RViz smoke test.
Describe which distributions actually ran. Keep Rolling failures visible. Compatibility
claims need source provenance and build/runtime evidence. Use native parameter YAML and
preserve unknown data. Unknown upstream features should produce useful messages.

Contributions are licensed under Apache 2.0. Report bugs with distro/Qt/RViz versions,
reproduction steps and a minimal native YAML file without confidential robot data.
