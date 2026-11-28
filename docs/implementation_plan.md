# Implementation sequence

1. Audit and record upstream revisions and compatibility matrix before implementation.
2. Implement a Qt-free YAML-backed native parameter document, centralized schemas,
   geometry using Boost.Geometry, velocity evaluator, coverage analysis and validator.
3. Build per-context, explicitly identified editor sessions with snapshot undo/redo;
   implement a narrow tabbed panel, coordinate editor, velocity plot, RViz rendering/tool.
4. Add passive ROS access through an isolated callback group on the existing RViz node,
   bounded asynchronous parameter requests, topic discovery, lifecycle/state/velocity/
   footprint/source subscriptions. Keep a live snapshot independent of the local draft.
5. Add isolated component demo, launch/config examples, unit/integration/plugin tests,
   lint and distribution CI. Build and run colcon test after each build.
6. Record actual verification and remaining limitations; do not label unrun distributions
   as verified. No live parameter application, velocity publishing, or lifecycle changes.
