#include "nav2_collision_monitor_editor/editor_session.hpp"

#include <utility>
#include <algorithm>
#include <stdexcept>

#include "QUndoCommand"
#include "nav2_collision_monitor_editor/compatibility.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"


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
std::string EditorSession::localFootprintTopic() const
{
  // Match the selected monitor's namespace; never choose another robot's costmap.
  const auto topic = RosInterface::resolveTopic(live.node, "local_costmap/published_footprint");
  const auto found = live.topics.find(topic);
  return found != live.topics.end() &&
         std::find(found->second.begin(), found->second.end(),
      "geometry_msgs/msg/PolygonStamped") !=
         found->second.end() ? topic : "";
}
std::optional<LivePolygon> EditorSession::robotFootprint() const
{
  if (!manual_footprint.empty()) {
    return LivePolygon{manual_footprint, footprint_frame.empty() ? baseFrame() : footprint_frame,
      rclcpp::Time(0, 0, RCL_ROS_TIME)};
  }
  return live.footprint;
}
Polygon EditorSession::inBaseFrame(const LivePolygon & footprint) const
{
  if (footprint.frame == baseFrame()) {return footprint.points;}
  auto *context = qobject_cast<rviz_common::DisplayContext *>(parent());
  Ogre::Vector3 base, source;
  Ogre::Quaternion base_rotation, source_rotation;
  if (!context || !context->getFrameManager()->getTransform(baseFrame(),
        footprint.stamp, base, base_rotation) ||
    !context->getFrameManager()->getTransform(footprint.frame, footprint.stamp,
        source, source_rotation))
  {
    throw std::runtime_error("Missing TF from " + footprint.frame + " to " +
          baseFrame());
  }
  Polygon points;
  for (const auto & point : footprint.points) {
    const auto p = base_rotation.Inverse() *
      (source + source_rotation * Ogre::Vector3(point.x, point.y, point.z) - base);
    points.push_back({p.x, p.y, p.z});
  }
  return points;
}
EditorSession::EditorSession(QObject *parent, const QString & name)
: QObject(parent), id(name), history(this)
{
  setObjectName("collision_monitor_editor_session_" + id);
  history.setUndoLimit(100);
  auto distro = qgetenv("ROS_DISTRO").trimmed().toLower();
  if (distro.isEmpty()) {
    distro = QByteArray(NAV2_EDITOR_BUILD_ROS_DISTRO);
  }
  if (distro == "lyrical") {
    draft.target = Distribution::Lyrical;
  } else if (distro == "rolling") {
    draft.target = Distribution::Rolling;
  } else {
    draft.target = Distribution::Jazzy;
  }
  export_baseline_ = draft;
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
YAML::Node EditorSession::zoneParameters(const std::string & name) const
{
  return !editing_zone_.empty() && editing_zone_ == name ? zone_working_ :
         parameter(draft.parameters(), name);
}
const std::string & EditorSession::editingZone() const {return editing_zone_;}
void EditorSession::beginZoneEdit(const std::string & name)
{
  if (!editing_zone_.empty()) {return;}
  const auto value = parameter(draft.parameters(), name);
  if (!value.IsMap()) {throw std::invalid_argument("Select a configured zone first");}
  zone_working_.reset(YAML::Clone(value));
  zone_original_.reset(YAML::Clone(value));
  zone_edit_section_ = draft.selected();
  editing_zone_ = name;
}
void EditorSession::editZone(const QString & label, const std::function<void(YAML::Node)> & change)
{
  if (!editing_zone_.empty() && zone == editing_zone_) {
    auto next = YAML::Clone(zone_working_);
    change(next);
    zone_working_.reset(next);
    notify();
    Q_EMIT zoneEditChanged();
  } else {
    const auto name = zone;
    edit(label, [&](Configuration & c) {change(parameter(c.parameters(), name));});
  }
}
void EditorSession::commitZoneEdit(
  const std::string & requested_name, const std::string & old_range, const std::string & new_range)
{
  const auto name = requested_name;
  if (editing_zone_.empty()) {return;}
  const auto old_name = editing_zone_;
  if (draft.selected() != zone_edit_section_ ||
    emitYaml(parameter(draft.parameters(), old_name)) != emitYaml(zone_original_))
  {
    throw std::invalid_argument("This zone changed while editing. Cancel and reopen the editor.");
  }
  auto value = YAML::Clone(zone_working_);
  if (!old_range.empty() && old_range != new_range) {
    if (parameter(value, new_range)) {
      throw std::invalid_argument("That range name is already in use");
    }
    auto ranges = identifiers(value, "velocity_polygons");
    auto found = std::find(ranges.begin(), ranges.end(), old_range);
    if (found == ranges.end()) {
      throw std::invalid_argument("Selected velocity range no longer exists");
    }
    *found = new_range;
    setParameter(value, new_range, parameter(value, old_range));
    value.remove(old_range);
    setParameter(value, "velocity_polygons", YAML::Node(ranges));
  }
  if (name != old_name && parameter(draft.parameters(), name)) {
    throw std::invalid_argument("That zone name is already in use");
  }
  edit("Edit zone", [&](Configuration & c) {
      auto p = c.parameters();
      if (name != old_name) {
        auto names = identifiers(p, "polygons");
        std::replace(names.begin(), names.end(), old_name, name);
        setParameter(p, "polygons", YAML::Node(names));
        p.remove(old_name);
      }
      setParameter(p, name, value);
  });
  editing_zone_.clear();
  zone_working_.reset(YAML::Node(YAML::NodeType::Undefined));
  zone = name;
  subpolygon = new_range;
  preview_geometry.reset();
  previous_selection.clear();
  notify();
}
void EditorSession::cancelZoneEdit()
{
  editing_zone_.clear();
  zone_working_.reset(YAML::Node(YAML::NodeType::Undefined));
  preview_geometry.reset();
  previous_selection.clear();
  notify();
}
void EditorSession::loadNodeConfiguration(const Configuration & config, const std::string & node)
{
  edit("Read node configuration", [&](Configuration & next) {next = config;});
  loaded_configuration_ = config;
  export_baseline_ = config;
  loaded_node_ = node;
  const auto names = identifiers(draft.parameters(), "polygons");
  zone = names.empty() ? "" : names.front();
  subpolygon.clear();
  vertex = -1;
  history.setClean();
  notify();
}
void EditorSession::rememberExportBaseline() {export_baseline_ = draft;}
const Configuration & EditorSession::exportBaseline() const {return export_baseline_;}
void EditorSession::clearNodeOrigin()
{
  loaded_configuration_.reset();
  loaded_node_.clear();
  notify();
}
std::string EditorSession::geometryOrigin() const
{
  if (!loaded_configuration_) {
    return "LOCAL";
  }
  return emitYaml(draft.parameters()) == emitYaml(loaded_configuration_->parameters()) ?
         "LOADED" : "MODIFIED (not applied)";
}
std::string EditorSession::geometryOrigin(const std::string & name) const
{
  const auto current = zoneParameters(name);
  if (name == editing_zone_ && emitYaml(current) != emitYaml(parameter(draft.parameters(), name))) {
    return "PENDING (not saved)";
  }
  if (!loaded_configuration_) {return "LOCAL";}
  const auto loaded = parameter(loaded_configuration_->parameters(), name);
  return loaded && emitYaml(current) == emitYaml(loaded) &&
         baseFrame() == stringValue(loaded_configuration_->parameters(), "base_frame_id",
           "base_footprint") ? "LOADED" : "MODIFIED (not applied)";
}
bool EditorSession::usesApproachFootprint(const std::string & name) const
{
  const auto node = zoneParameters(name);
  if (stringValue(node, "type") != "polygon" || stringValue(node, "action_type") != "approach") {
    return false;
  }
  try {
    return readPoints(parameter(node, "points")).size() < 4;
  } catch (...) {
    return true;
  }
}
std::map<std::string, std::string> EditorSession::approachFootprintTopics() const
{
  std::map<std::string, std::string> topics;
  for (const auto & name : identifiers(draft.parameters(), "polygons")) {
    if (!usesApproachFootprint(name)) {
      continue;
    }
    const auto node = zoneParameters(name);
    auto topic = stringValue(node, "footprint_topic");
    if (!parameter(node, "footprint_topic")) {
      for (const auto & field : zoneFields(draft.target, node, name)) {
        if (field.key == "footprint_topic") {
          topic = field.default_value.as<std::string>();
        }
      }
    }
    topics[name] = topic;
  }
  return topics;
}
bool EditorSession::usesOfflineApproachFootprint(const std::string & name) const
{
  return usesApproachFootprint(name) && !live.connected && !manual_footprint.empty() &&
         !approach_geometry.count(name) && !live.approach_footprints.count(name);
}
Polygon EditorSession::approachFootprintGeometry(const std::string & name) const
{
  const auto found = approach_geometry.find(name);
  if (found != approach_geometry.end()) {return found->second;}
  return usesOfflineApproachFootprint(name) ? inBaseFrame(*robotFootprint()) : Polygon{};
}
std::vector<Polygon> EditorSession::approachPreview(const std::string & name) const
{
  if (!show_approach_preview) {
    return {};
  }
  auto node = YAML::Clone(zoneParameters(name));
  if (stringValue(node, "action_type") != "approach") {
    return {};
  }
  Velocity preview_velocity = velocity;
  if (approach_use_live_velocity) {
    if (!live.input || live.input_age < 0 || live.input_age > 1.0) {
      throw std::invalid_argument("Approach preview waiting for live input velocity (age <= 1 s)");
    }
    preview_velocity = *live.input;
  }
  Polygon footprint;
  if (name == zone && preview_geometry) {
    footprint = *preview_geometry;
  } else if (usesApproachFootprint(name)) {
    footprint = approachFootprintGeometry(name);
  } else if (stringValue(node, "type") == "circle") {
    const double radius = numberValue(node, "radius");
    if (radius > 0 && std::isfinite(radius)) {
      footprint = regularPolygon(64, radius);
    }
  } else if (stringValue(node, "type") == "velocity_polygon") {
    const auto previous = previous_selection.find(name);
    const auto selection = evaluateVelocity(node, preview_velocity, draft.target,
      previous == previous_selection.end() ? std::nullopt : previous->second);
    if (selection.selected) {
      footprint = readPoints(parameter(parameter(node, *selection.selected), "points"));
    }
  } else {
    footprint = readPoints(parameter(node, "points"));
  }
  applyDefaults(node, zoneFields(draft.target, node, name));
  return approachMotionPreview(footprint, preview_velocity,
    numberValue(node, "time_before_collision"), numberValue(node, "simulation_time_step"));
}
std::string EditorSession::configurationStatus() const
{
  if (!loaded_configuration_) {
    return "Local configuration — not loaded from a running node";
  }
  return geometryOrigin() == "LOADED" ?
         "Loaded from " + loaded_node_ + " — unchanged since read" :
         "Locally modified — not applied (loaded from " + loaded_node_ + ")";
}
YAML::Node EditorSession::selectedGeometryNode() const
{
  auto node = zoneParameters(zone);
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
  if (usesApproachFootprint(zone)) {
    try {
      return approachFootprintGeometry(zone);
    } catch (const std::exception &) {
      return {};  // Missing TF is reported by the display and geometry view.
    }
  }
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
void EditorSession::setPreviewGeometry(std::optional<Polygon> polygon)
{
  preview_geometry = std::move(polygon);
  Q_EMIT previewChanged();
}
void EditorSession::setGeometry(const Polygon & polygon)
{
  const auto sub = subpolygon;
  editZone("Edit geometry", [&](YAML::Node node) {
      if (stringValue(node, "type") == "velocity_polygon") {node.reset(parameter(node, sub));}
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
  auto action = stringValue(zoneParameters(name), "action_type");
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
      auto node = zoneParameters(name);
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
