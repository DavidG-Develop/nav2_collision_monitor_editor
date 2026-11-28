#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
#include <functional>
#include <map>
#include <optional>
#include <string>

#include "QColor"
#include "QObject"
#include "QUndoStack"
#include "nav2_collision_monitor_editor/configuration_model.hpp"
#include "nav2_collision_monitor_editor/ros_interface.hpp"
#include "nav2_collision_monitor_editor/velocity_polygon_evaluator.hpp"


namespace rviz_common
{
class DisplayContext;
}
namespace nav2_collision_monitor_editor
{
class EditorSession : public QObject
{
  Q_OBJECT

public:
  EditorSession(QObject *parent, const QString & id);
  void edit(const QString & label, const std::function<void(Configuration &)> & change);
  void replace(const Configuration & config);
  YAML::Node selectedGeometryNode() const;
  Polygon geometry() const;
  void setGeometry(const Polygon & polygon);
  std::string baseFrame() const;
  QColor zoneColor(const std::string & name) const;
  void notify();
  QString id;
  Configuration draft;
  std::string zone, subpolygon;
  std::optional<Polygon> preview_geometry;
  int vertex{-1};
  int edit_mode{0};
  bool snapping{true};
  double grid{0.05};
  double opacity{0.25};
  bool rotate_origin{false};
  Velocity velocity;
  VelocityEnvelope envelope;
  std::map<std::string, std::optional<std::string>> previous_selection;
  std::map<std::string, QColor> colors;
  Polygon manual_footprint;
  LiveSnapshot live;
  std::size_t revision{0};
  QUndoStack history;

Q_SIGNALS:
  void changed();
};
EditorSession * findSession(rviz_common::DisplayContext *context, const QString & id);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
