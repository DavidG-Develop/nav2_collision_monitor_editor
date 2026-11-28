#include "nav2_collision_monitor_editor/editor_display.hpp"

#include <memory>
#include <algorithm>
#include <cmath>

#include "OgreManualObject.h"
#include "OgreMaterialManager.h"
#include "OgreSceneManager.h"
#include "OgreSceneNode.h"
#include "OgreTechnique.h"
#include "QTimer"
#include "QUuid"
#include "nav2_collision_monitor_editor/editor_session.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/status_property.hpp"
#include "rviz_common/properties/string_property.hpp"
#include "rviz_rendering/objects/movable_text.hpp"


namespace nav2_collision_monitor_editor
{
struct EditorDisplay::Impl
{
  rviz_common::properties::StringProperty *session_id;
  QTimer timer;
  Ogre::SceneManager *manager{nullptr};
  Ogre::ManualObject *object{nullptr};
  Ogre::SceneNode *root{nullptr};
  Ogre::MaterialPtr material;
  std::vector<std::unique_ptr<rviz_rendering::MovableText>> labels;
  std::vector<Ogre::SceneNode *> label_nodes;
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
  connect(&impl_->timer, &QTimer::timeout, this, [this]() {render();});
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
  impl_->timer.start(100);
  render();
}
void EditorDisplay::onDisable()
{
  impl_->timer.stop();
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
  impl_->clear();
  clearStatuses();
  auto *session = findSession(context_, impl_->session_id->getString());
  using Status = rviz_common::properties::StatusProperty;
  if (!session) {
    setStatus(Status::Warn, "Session",
              "No unique editor session; set Session property to a panel ID.");
    return;
  }
  setStatus(Status::Ok, "Session", session->id);
  auto draw = [&](const Polygon & points, const std::string & frame, QColor color,
    const std::string & label, bool fill, bool vertices,
    rclcpp::Time stamp = rclcpp::Time(0, 0, RCL_ROS_TIME))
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
      impl_->object->begin(impl_->material->getName(), Ogre::RenderOperation::OT_LINE_STRIP);
      for (auto point : points) {
        vertex(point, 1.0);
      }
      if (points.size() > 1) {
        vertex(points.front(), 1.0);
      }
      impl_->object->end();
      if (fill && points.size() <= 512) {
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
      if (!label.empty()) {
        auto text = std::make_unique<rviz_rendering::MovableText>(
          label, "Liberation Sans", 0.09,
          Ogre::ColourValue(color.redF(), color.greenF(), color.blueF()));
        auto *node = scene_node_->createChildSceneNode();
        auto bounds = boundingRectangle(points);
        const auto label_position = bounds.size() == 4 ? bounds[3] : points.front();
        node->setPosition(position + rotation * Ogre::Vector3(label_position.x, label_position.y,
          0.15));
        node->attachObject(text.get());
        impl_->label_nodes.push_back(node);
        impl_->labels.push_back(std::move(text));
      }
    };
  try {
    for (const auto & name : identifiers(session->draft.parameters(), "polygons")) {
      auto zone = parameter(session->draft.parameters(), name);
      Polygon points;
      const auto type = stringValue(zone, "type");
      if (type == "velocity_polygon") {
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
      draw(points, session->baseFrame(), color, "DRAFT " + name, true, session->zone == name);
      if (session->zone == name && type == "velocity_polygon" && !session->subpolygon.empty()) {
        draw(session->geometry(), session->baseFrame(), QColor(240, 240, 240),
          "EDIT " + name + "/" + session->subpolygon, false, true);
      }
    }
    for (const auto & entry : session->live.polygons) {
      draw(entry.second.points, entry.second.frame, QColor(50, 240, 190), "LIVE " + entry.first,
           false, false, entry.second.stamp);
    }
    if (session->live.footprint) {
      draw(session->live.footprint->points, session->live.footprint->frame, QColor(180, 100, 240),
           "ROBOT footprint", false, false, session->live.footprint->stamp);
    }
    draw(session->manual_footprint, session->baseFrame(), QColor(180, 100, 240),
         "MANUAL footprint", false, false);
  } catch (const std::exception & e) {
    setStatus(Status::Error, "Geometry", e.what());
  }
  context_->queueRender();
}
}  // namespace nav2_collision_monitor_editor
PLUGINLIB_EXPORT_CLASS(nav2_collision_monitor_editor::EditorDisplay, rviz_common::Display)
