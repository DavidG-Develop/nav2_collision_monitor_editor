#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_TOOL_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_TOOL_HPP_

#include "QPointer"
#include "nav2_collision_monitor_editor/editor_session.hpp"
#include "rviz_common/tool.hpp"


namespace rviz_common
{
namespace properties
{
class StringProperty;
}
}  // namespace rviz_common
namespace nav2_collision_monitor_editor
{
class EditorTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  EditorTool();
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;
  int processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel) override;

private:
  void cancel();
  void finish();
  rviz_common::properties::StringProperty * session_id_;
  QPointer<EditorSession> session_;
  Polygon original_, working_;
  Point anchor_;
  bool dragging_{false}, creating_{false};
  int vertex_{-1};
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_TOOL_HPP_
