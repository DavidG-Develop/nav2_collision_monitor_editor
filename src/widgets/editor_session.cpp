#include "nav2_collision_monitor_editor/editor_session.hpp"

#include <utility>

#include "QUndoCommand"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "rviz_common/display_context.hpp"


namespace nav2_collision_monitor_editor
{
namespace
{
class SnapshotCommand : public QUndoCommand
{
public:
  SnapshotCommand(EditorSession *session, const QString & label, Configuration next)
  : QUndoCommand(label), session_(session), before_(session->draft), after_(std::move(next))
  {
  }
  void undo() override
  {
    session_->replace(before_);
  }
  void redo() override
  {
    session_->replace(after_);
  }

private:
  EditorSession *session_;
  Configuration before_, after_;
};
}  // namespace
EditorSession::EditorSession(QObject *parent, const QString & name)
: QObject(parent), id(name), history(this)
{
  setObjectName("collision_monitor_editor_session_" + id);
  history.setUndoLimit(100);
}
void EditorSession::edit(const QString & label, const std::function<void(Configuration &)> & change)
{
  Configuration next = draft;
  change(next);
  if (next.serialize() != draft.serialize() || next.target != draft.target ||
    next.selected() != draft.selected())
  {
    history.push(new SnapshotCommand(this, label, next));
  }
}
void EditorSession::replace(const Configuration & config)
{
  draft = config;
  preview_geometry.reset();
  previous_selection.clear();
  notify();
}
YAML::Node EditorSession::selectedGeometryNode() const
{
  auto node = parameter(draft.parameters(), zone);
  if (stringValue(node, "type") == "velocity_polygon") {
    return parameter(node, subpolygon);
  }
  return node;
}
Polygon EditorSession::geometry() const
{
  if (preview_geometry) {
    return *preview_geometry;
  }
  auto node = selectedGeometryNode();
  if (stringValue(node, "type") == "circle") {
    double radius = numberValue(node, "radius");
    return radius > 0 && std::isfinite(radius) ? regularPolygon(64, radius) : Polygon{};
  }
  try {
    return readPoints(parameter(node, "points"));
  } catch (...) {
    return {};
  }
}
void EditorSession::setGeometry(const Polygon & polygon)
{
  const auto z = zone, sub = subpolygon;
  edit("Edit geometry",
    [ = ](Configuration & config)
    {
      auto node = parameter(config.parameters(), z);
      if (stringValue(node, "type") == "velocity_polygon") {
        node.reset(parameter(node, sub));
      }
      setParameter(node, "points", writePoints(polygon));
       });
}
std::string EditorSession::baseFrame() const
{
  return stringValue(draft.parameters(), "base_frame_id", "base_footprint");
}
QColor EditorSession::zoneColor(const std::string & name) const
{
  auto found = colors.find(name);
  if (found != colors.end()) {
    return found->second;
  }
  auto action = stringValue(parameter(draft.parameters(), name), "action_type");
  if (action == "slowdown") {
    return QColor(255, 140, 0);
  }
  if (action == "limit") {
    return QColor(240, 215, 30);
  }
  if (action == "approach") {
    return QColor(50, 140, 255);
  }
  if (action == "none") {
    return QColor(150, 150, 150);
  }
  return QColor(240, 60, 60);
}
void EditorSession::notify()
{
  try {
    for (const auto & name : identifiers(draft.parameters(), "polygons")) {
      auto node = parameter(draft.parameters(), name);
      if (stringValue(node, "type") == "velocity_polygon") {
        previous_selection[name] = evaluateVelocity(node, velocity, draft.target,
            previous_selection[name]).selected;
      }
    }
  } catch (const std::exception &) {
    // Invalid drafts remain editable; validation reports their malformed fields.
  }
  ++revision;
  Q_EMIT changed();
}
EditorSession * findSession(rviz_common::DisplayContext *context, const QString & id)
{
  if (!context) {
    return nullptr;
  }
  const auto sessions =
    context->findChildren<EditorSession *>(QString(), Qt::FindDirectChildrenOnly);
  if (id.isEmpty()) {
    return sessions.size() == 1 ? sessions.front() : nullptr;
  }
  for (auto *session : sessions) {
    if (session->id == id) {
      return session;
    }
  }
  return nullptr;
}
}  // namespace nav2_collision_monitor_editor
