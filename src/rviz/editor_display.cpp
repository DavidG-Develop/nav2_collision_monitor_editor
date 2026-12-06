#include "nav2_collision_monitor_editor/editor_display.hpp"

#include <memory>
#include <algorithm>
#include <cmath>
#include <limits>

#include "OgreManualObject.h"
#include "OgreMaterialManager.h"
#include "OgreSceneManager.h"
#include "OgreSceneNode.h"
#include "OgreTechnique.h"
#include "QTimer"
#include "QPointer"
#include "QUuid"
#include "nav2_collision_monitor_editor/editor_session.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/status_property.hpp"
#include "rviz_common/properties/string_property.hpp"
#include "rviz_common/properties/bool_property.hpp"
#include "rviz_rendering/objects/movable_text.hpp"


namespace nav2_collision_monitor_editor
{
struct EditorDisplay::Impl
{
  rviz_common::properties::StringProperty *session_id;
  rviz_common::properties::BoolProperty *show_labels, *show_fills, *show_live;
  QTimer timer, interaction_timer;
  QPointer<EditorSession> bound_session;
  QMetaObject::Connection preview_connection, change_connection;
  Ogre::SceneManager *manager{nullptr};
  Ogre::ManualObject *object{nullptr};
  Ogre::SceneNode *root{nullptr};
  Ogre::MaterialPtr material;
  std::vector<std::unique_ptr<rviz_rendering::MovableText>> labels;
  std::vector<Ogre::SceneNode *> label_nodes;
  std::size_t next_label{0};
  std::size_t origin_revision{std::numeric_limits<std::size_t>::max()};
  std::map<std::string, std::string> geometry_origins;
  void beginFrame()
  {
    next_label = 0;
    for (auto *node : label_nodes) {
      node->setVisible(false);
    }
    object->clear();
  }
  void clear()
  {
    for (auto *node : label_nodes) {
      node->detachAllObjects();
      manager->destroySceneNode(node);
    }
    label_nodes.clear();
    labels.clear();
    if (object) {
      object->clear();
    }
  }
  ~Impl()
  {
    timer.stop();
    interaction_timer.stop();
    clear();
    if (object) {
      root->detachObject(object);
      manager->destroyManualObject(object);
    }
    if (material) {
      Ogre::MaterialManager::getSingleton().remove(material->getName());
    }
  }
};
EditorDisplay::EditorDisplay()
: impl_(std::make_unique<Impl>())
{
  impl_->session_id = new rviz_common::properties::StringProperty(
      "Session", "", "Panel session ID. Empty binds only when exactly one editor panel exists.",
      this);
  impl_->show_labels = new rviz_common::properties::BoolProperty(
    "Labels", true, "Polygon names. Text objects are reused between updates.", this);
  impl_->show_fills = new rviz_common::properties::BoolProperty(
    "Filled polygons", false, "Optional polygon triangulation and transparent fills.", this);
  impl_->show_live = new rviz_common::properties::BoolProperty(
    "Live overlays", false, "Overlay live published zones.", this);
  connect(&impl_->timer, &QTimer::timeout, this, [this]() {render();});
  impl_->interaction_timer.setSingleShot(true);
  impl_->interaction_timer.setInterval(16);
  connect(&impl_->interaction_timer, &QTimer::timeout, this, [this]() {render();});
}
EditorDisplay::~EditorDisplay() = default;
void EditorDisplay::onInitialize()
{
  impl_->manager = scene_manager_;
  impl_->root = scene_node_;
  impl_->object = scene_manager_->createManualObject();
  impl_->object->setDynamic(true);
  scene_node_->attachObject(impl_->object);
  auto name =
    "collision_editor_" + QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
  impl_->material = Ogre::MaterialManager::getSingleton().create(
      name, Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
  auto *pass = impl_->material->getTechnique(0)->getPass(0);
  pass->setLightingEnabled(false);
  pass->setVertexColourTracking(Ogre::TVC_DIFFUSE);
  pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
  pass->setDepthWriteEnabled(false);
  pass->setCullingMode(Ogre::CULL_NONE);
  pass->setPointSize(8.0);
}
void EditorDisplay::onEnable()
{
  impl_->timer.start(250);
  render();
}
void EditorDisplay::onDisable()
{
  impl_->timer.stop();
  impl_->interaction_timer.stop();
  impl_->clear();
}
void EditorDisplay::reset()
{
  rviz_common::Display::reset();
  impl_->clear();
}
void EditorDisplay::render()
{
  if (!impl_->object || !isEnabled()) {
    return;
  }
  impl_->beginFrame();
  clearStatuses();
  auto *session = findSession(context_, impl_->session_id->getString());
  using Status = rviz_common::properties::StatusProperty;
  if (!session) {
    setStatus(Status::Warn, "Session",
              "No unique editor session; set Session property to a panel ID.");
    return;
  }
  if (impl_->bound_session != session) {
    QObject::disconnect(impl_->preview_connection);
    QObject::disconnect(impl_->change_connection);
    impl_->bound_session = session;
    impl_->origin_revision = std::numeric_limits<std::size_t>::max();
    auto schedule = [this]() {
        if (isEnabled() && !impl_->interaction_timer.isActive()) {
          impl_->interaction_timer.start();
        }
      };
    impl_->preview_connection = connect(session, &EditorSession::previewChanged, this, schedule);
    impl_->change_connection = connect(session, &EditorSession::changed, this, schedule);
  }
  setStatus(Status::Ok, "Session", session->id);
  auto draw = [&](const Polygon & points, const std::string & frame, QColor color,
    const std::string & label, bool fill, bool vertices,
    rclcpp::Time stamp = rclcpp::Time(0, 0, RCL_ROS_TIME), bool dashed = false)
    {
      if (points.empty()) {
        return;
      }
      const bool finite = std::all_of(points.begin(), points.end(), [](Point point) {
            return std::isfinite(static_cast<float>(point.x)) &&
                   std::isfinite(static_cast<float>(point.y)) &&
                   std::isfinite(static_cast<float>(point.z));
        });
      if (!finite) {
        setStatus(Status::Error, "Geometry: " + QString::fromStdString(label),
          "Geometry has non-finite or unrenderable coordinates; correct them in the table.");
        return;
      }
      Ogre::Vector3 position;
      Ogre::Quaternion rotation;
      if (!context_->getFrameManager()->getTransform(frame, stamp, position, rotation)) {
        setStatus(Status::Warn, "TF: " + QString::fromStdString(frame),
                "Missing transform to RViz fixed frame; geometry hidden.");
        return;
      }
      deleteStatus("TF: " + QString::fromStdString(frame));
      auto vertex = [&](Point point, double alpha)
        {
          impl_->object->position(position + rotation * Ogre::Vector3(point.x, point.y,
          point.z + 0.02));
          impl_->object->colour(color.redF(), color.greenF(), color.blueF(), alpha);
        };
      if (dashed) {
        impl_->object->begin(impl_->material->getName(), Ogre::RenderOperation::OT_LINE_LIST);
        const auto limit = std::max<std::size_t>(1,
          std::min<std::size_t>(32, 2048 / points.size()));
        for (std::size_t edge = 0; edge < points.size(); ++edge) {
          const auto a = points[edge], b = points[(edge + 1) % points.size()];
          const auto count = static_cast<std::size_t>(std::min<double>(limit,
            std::max(1.0, std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.08))));
          for (std::size_t dash = 0; dash < count; ++dash) {
            for (double fraction : {static_cast<double>(dash) / count,
                (static_cast<double>(dash) + 0.55) / count})
            {
              vertex({a.x + (b.x - a.x) * fraction, a.y + (b.y - a.y) * fraction,
                  a.z + (b.z - a.z) * fraction}, 0.65);
            }
          }
        }
        impl_->object->end();
      } else {
        impl_->object->begin(impl_->material->getName(), Ogre::RenderOperation::OT_LINE_STRIP);
        for (auto point : points) {
          vertex(point, 1.0);
        }
        if (points.size() > 1) {
          vertex(points.front(), 1.0);
        }
        impl_->object->end();
      }
      if (fill && !session->preview_geometry && impl_->show_fills->getBool() &&
        points.size() <= 512)
      {
        auto triangles = triangulate(points);
        if (!triangles.empty()) {
          impl_->object->begin(impl_->material->getName(), Ogre::RenderOperation::OT_TRIANGLE_LIST);
          for (auto point : triangles) {
            vertex(point, session->opacity);
          }
          impl_->object->end();
        } else {
          setStatus(Status::Warn, "Geometry: " + QString::fromStdString(label),
                  "Invalid geometry; fill is hidden. See Validation tab.");
        }
      }
      if (vertices) {
        impl_->object->begin(impl_->material->getName(), Ogre::RenderOperation::OT_POINT_LIST);
        for (std::size_t i = 0; i < points.size(); ++i) {
          const auto p = points[i];
          impl_->object->position(position + rotation * Ogre::Vector3(p.x, p.y, 0.04));
          impl_->object->colour(
            static_cast<int>(i) == session->vertex ?
                  Ogre::ColourValue::White :
                  Ogre::ColourValue(color.redF(), color.greenF(), color.blueF()));
        }
        impl_->object->end();
      }
      if (impl_->show_labels->getBool() && !label.empty()) {
        const auto index = impl_->next_label++;
        if (index == impl_->labels.size()) {
          auto text = std::make_unique<rviz_rendering::MovableText>(
            label, "Liberation Sans", 0.09,
            Ogre::ColourValue(color.redF(), color.greenF(), color.blueF()));
          auto *label_node = scene_node_->createChildSceneNode();
          label_node->attachObject(text.get());
          impl_->label_nodes.push_back(label_node);
          impl_->labels.push_back(std::move(text));
        }
        auto *node = impl_->label_nodes[index];
        if (impl_->labels[index]->getCaption() != label) {
          impl_->labels[index]->setCaption(label);
        }
        impl_->labels[index]->setColor(
          Ogre::ColourValue(color.redF(), color.greenF(), color.blueF()));
        node->setVisible(true);
        auto bounds = boundingRectangle(points);
        const auto label_position = bounds.size() == 4 ? bounds[3] : points.front();
        node->setPosition(position + rotation * Ogre::Vector3(label_position.x, label_position.y,
          0.15));
      }
    };
  try {
    if (impl_->origin_revision != session->revision) {
      impl_->geometry_origins.clear();
      for (const auto & name : identifiers(session->draft.parameters(), "polygons")) {
        impl_->geometry_origins[name] = session->geometryOrigin(name);
      }
      impl_->origin_revision = session->revision;
    }
    for (const auto & name : identifiers(session->draft.parameters(), "polygons")) {
      auto zone = session->zoneParameters(name);
      Polygon points;
      const auto type = stringValue(zone, "type");
      const bool approach = session->usesApproachFootprint(name);
      const bool offline_footprint = session->usesOfflineApproachFootprint(name);
      if (approach) {
        try {
          points = session->approachFootprintGeometry(name);
        } catch (const std::exception & e) {
          setStatus(Status::Warn, "Footprint: " + QString::fromStdString(name), e.what());
          continue;
        }
        if (offline_footprint) {
          setStatus(Status::Ok, "Footprint: " + QString::fromStdString(name),
            "Offline preview using the robot footprint; no footprint topic message received.");
        } else if (points.empty()) {
          const auto detail = session->approach_status.find(name);
          setStatus(Status::Warn, "Footprint: " + QString::fromStdString(name),
            detail == session->approach_status.end() ? "Waiting for approach footprint" :
            QString::fromStdString(detail->second));
        }
      } else if (type == "velocity_polygon") {
        auto selection = evaluateVelocity(zone, session->velocity, session->draft.target,
                                          session->previous_selection[name]);
        if (selection.selected) {
          points = readPoints(parameter(parameter(zone, *selection.selected), "points"));
        }
      } else if (type == "circle") {
        double radius = numberValue(zone, "radius");
        if (radius > 0 && std::isfinite(radius)) {
          points = regularPolygon(64, radius);
        }
      } else {
        points = readPoints(parameter(zone, "points"));
      }
      if (session->zone == name && type != "velocity_polygon") {
        points = session->geometry();
      }
      auto color = session->zoneColor(name);
      if (!boolValue(zone, "enabled", true)) {
        color = QColor(120, 120, 120);
      }
      draw(points, session->baseFrame(), color,
          impl_->geometry_origins[name] + " " + name +
        (offline_footprint ? " [offline footprint preview]" : approach ? " [footprint topic]" :
        type == "velocity_polygon" ? " [velocity preview]" : ""),
          true, session->zone == name && !approach);
      if (session->zone == name && type == "velocity_polygon" && !session->subpolygon.empty()) {
        draw(session->geometry(), session->baseFrame(), QColor(240, 240, 240),
          "EDIT " + name + "/" + session->subpolygon, false, true);
      }
    }
    if (session->show_approach_preview) {
      for (const auto & name : identifiers(session->draft.parameters(), "polygons")) {
        try {
          const auto poses = session->approachPreview(name);
          for (std::size_t i = 0; i < poses.size(); ++i) {
            const auto label = i + 1 == poses.size() ? "APPROACH MOTION PREVIEW " + name +
              (session->usesOfflineApproachFootprint(name) ? " [offline footprint]" : "") +
              (session->approach_use_live_velocity ? " [live input]" : " [simulated velocity]") :
              "";
            draw(poses[i], session->baseFrame(), QColor(100, 175, 255), label, false, false,
              rclcpp::Time(0, 0, RCL_ROS_TIME), true);
          }
        } catch (const std::exception & e) {
          setStatus(Status::Warn, "Approach preview: " + QString::fromStdString(name), e.what());
        }
      }
    }
    if (impl_->show_live->getBool()) {
      for (const auto & entry : session->live.polygons) {
        draw(entry.second.points, entry.second.frame, QColor(50, 240, 190),
          "LIVE PUBLISHED " + entry.first,
           false, false, entry.second.stamp);
      }
    }
    if (session->show_footprint) {
      if (const auto footprint = session->robotFootprint()) {
        draw(footprint->points, footprint->frame, QColor(180, 100, 240),
          "ROBOT footprint", false, false, footprint->stamp);
      }
    }
  } catch (const std::exception & e) {
    setStatus(Status::Error, "Geometry", e.what());
  }
  context_->queueRender();
}
}  // namespace nav2_collision_monitor_editor
PLUGINLIB_EXPORT_CLASS(nav2_collision_monitor_editor::EditorDisplay, rviz_common::Display)
