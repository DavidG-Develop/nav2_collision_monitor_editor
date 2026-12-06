#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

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
  YAML::Node zoneParameters(const std::string & name) const;
  const std::string & editingZone() const;
  void beginZoneEdit(const std::string & name);
  void editZone(const QString & label, const std::function<void(YAML::Node)> & change);
  void commitZoneEdit(
    const std::string & name, const std::string & old_range = "",
    const std::string & new_range = "");
  void cancelZoneEdit();
  void loadNodeConfiguration(const Configuration & config, const std::string & node);
  void clearNodeOrigin();
  void rememberExportBaseline();
  const Configuration & exportBaseline() const;
  std::string configurationStatus() const;
  std::string geometryOrigin() const;
  std::string geometryOrigin(const std::string & name) const;
  bool usesApproachFootprint(const std::string & name) const;
  bool usesOfflineApproachFootprint(const std::string & name) const;
  Polygon approachFootprintGeometry(const std::string & name) const;
  std::map<std::string, std::string> approachFootprintTopics() const;
  std::vector<Polygon> approachPreview(const std::string & name) const;
  YAML::Node selectedGeometryNode() const;
  Polygon geometry() const;
  void setGeometry(const Polygon & polygon);
  void setPreviewGeometry(std::optional<Polygon> polygon);
  std::string baseFrame() const;
  std::string localFootprintTopic() const;
  std::optional<LivePolygon> robotFootprint() const;
  Polygon inBaseFrame(const LivePolygon & footprint) const;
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
  bool show_approach_preview{true};
  bool approach_use_live_velocity{false};
  Velocity velocity;
  VelocityEnvelope envelope;
  std::map<std::string, std::optional<std::string>> previous_selection;
  std::map<std::string, QColor> colors;
  Polygon manual_footprint;
  std::string footprint_frame;
  bool show_footprint{true};
  std::map<std::string, Polygon> approach_geometry;
  std::map<std::string, std::string> approach_status;
  LiveSnapshot live;
  std::size_t revision{0};
  QUndoStack history;

private:
  std::optional<Configuration> loaded_configuration_;
  Configuration export_baseline_;
  std::string loaded_node_;
  std::string editing_zone_;
  YAML::Node zone_working_, zone_original_;
  KeyPath zone_edit_section_;

Q_SIGNALS:
  void changed();
  void previewChanged();
  void zoneEditChanged();
};
EditorSession * findSession(rviz_common::DisplayContext *context, const QString & id);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_SESSION_HPP_
