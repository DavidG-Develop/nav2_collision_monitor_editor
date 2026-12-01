#include "nav2_collision_monitor_editor/editor_tool.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "OgreCamera.h"
#include "OgrePlane.h"
#include "OgreRay.h"
#include "OgreViewport.h"
#include "QKeyEvent"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/string_property.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "rviz_rendering/render_window.hpp"


namespace nav2_collision_monitor_editor
{
EditorTool::EditorTool()
{
  shortcut_key_ = 'e';
  access_all_keys_ = true;
  session_id_ = new rviz_common::properties::StringProperty(
      "Session", "", "Panel session ID. Empty binds only when exactly one editor panel exists.",
      getPropertyContainer());
}
void EditorTool::activate()
{
  setStatus(
      "Select a session in Tool Properties if multiple panels exist. Ctrl-click inserts; "
      "right-click/Delete removes; Enter finishes; Escape cancels.");
}
void EditorTool::deactivate()
{
  cancel();
}
void EditorTool::cancel()
{
  if (session_) {
    session_->setPreviewGeometry(std::nullopt);
  }
  original_.clear();
  working_.clear();
  creating_ = false;
  dragging_ = false;
}
void EditorTool::finish()
{
  if (!session_) {
    return;
  }
  if (!working_.empty()) {
    session_->setGeometry(working_);
  }
  cancel();
}
int EditorTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  auto *selected_session = findSession(context_, session_id_->getString());
  if (session_ != selected_session) {
    cancel();
    session_ = selected_session;
  }
  if (!session_ || session_->zone.empty()) {
    setStatus("Select an editor session and zone first.");
    return 0;
  }
  if (session_->usesApproachFootprint(session_->zone)) {
    setStatus("Approach geometry follows its footprint topic and is read-only.");
    return 0;
  }
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  if (!context_->getFrameManager()->getTransform(session_->baseFrame(), position, orientation)) {
    setStatus("Editing disabled: missing transform from editor base frame to RViz fixed frame.");
    cancel();
    return 0;
  }
  auto *window = event.panel->getRenderWindow();
  auto *camera = rviz_rendering::RenderWindowOgreAdapter::getOgreCamera(window);
  auto *viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(window);
  if (!camera || !viewport || !viewport->getActualWidth() || !viewport->getActualHeight()) {
    return 0;
  }
  const auto ray =
    camera->getCameraToViewportRay(static_cast<float>(event.x) / viewport->getActualWidth(),
                                     static_cast<float>(event.y) / viewport->getActualHeight());
  // Intersect the actual base-frame XY plane, which can be tilted in the RViz fixed frame.
  const Ogre::Plane plane(orientation * Ogre::Vector3::UNIT_Z, position);
  const auto intersection = ray.intersects(plane);
  if (!intersection.first) {
    setStatus("Mouse ray does not intersect the editor base plane.");
    return 0;
  }
  const auto local = orientation.Inverse() * (ray.getPoint(intersection.second) - position);
  Point point{local.x, local.y};
  if (session_->snapping && session_->grid > 0) {
    point.x = std::round(point.x / session_->grid) * session_->grid;
    point.y = std::round(point.y / session_->grid) * session_->grid;
  }
  const bool circle =
    stringValue(session_->zoneParameters(session_->zone), "type") == "circle";
  if (circle) {
    if (session_->edit_mode != 4) {
      setStatus("Circle center is the base-frame origin. Select Resize circle.");
      return 0;
    }
    if (event.leftUp()) {
      const double radius = std::hypot(point.x, point.y);
      session_->editZone("Resize circle", [radius](YAML::Node node) {
          setParameter(node, "radius", doubleNode(radius));
      });
    }
    return Render;
  }
  if (session_->edit_mode == 1) {
    if (event.type == QEvent::MouseButtonDblClick) {
      finish();
      return Render;
    }
    if (event.leftDown()) {
      if (!creating_) {
        original_ = session_->geometry();
        working_.clear();
        creating_ = true;
      }
      working_.push_back(point);
      session_->setPreviewGeometry(working_);
    }
    return Render;
  }
  if (event.leftDown() || event.rightDown()) {
    original_ = session_->geometry();
    working_ = original_;
    anchor_ = point;
    double nearest = std::numeric_limits<double>::max();
    vertex_ = -1;
    for (std::size_t i = 0; i < working_.size(); ++i) {
      double distance = std::hypot(point.x - working_[i].x, point.y - working_[i].y);
      if (distance < nearest) {
        nearest = distance;
        vertex_ = i;
      }
    }
    const double threshold = std::max(0.08, session_->grid * 1.5);
    if (event.rightDown() && nearest < threshold && vertex_ >= 0) {
      working_.erase(working_.begin() + vertex_);
      finish();
      return Render;
    }
    if (event.control() && working_.size() > 1) {
      std::size_t edge = 0;
      double distance = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i < working_.size(); ++i) {
        double d = edgeDistance(point, working_[i], working_[(i + 1) % working_.size()]);
        if (d < distance) {
          distance = d;
          edge = i;
        }
      }
      if (distance <= threshold) {
        working_.insert(working_.begin() + edge + 1, point);
        finish();
      }
      return Render;
    }
    if (session_->edit_mode == 0 && nearest > threshold) {
      for (const auto & name : identifiers(session_->draft.parameters(), "polygons")) {
        auto zone = session_->zoneParameters(name);
        if (!session_->editingZone().empty() && name != session_->editingZone()) {continue;}
        if (stringValue(zone, "type") != "polygon") {
          continue;
        }
        try {
          if (contains(readPoints(parameter(zone, "points")), point)) {
            session_->zone = name;
            session_->subpolygon.clear();
            session_->notify();
            break;
          }
        } catch (...) {
        }
      }
      return Render;
    }
    session_->vertex = vertex_;
    dragging_ = event.leftDown();
  }
  if (dragging_ && event.type == QEvent::MouseMove) {
    working_ = original_;
    if (session_->edit_mode == 2) {
      working_ = nav2_collision_monitor_editor::transform(original_,
          {point.x - anchor_.x, point.y - anchor_.y}, 0);
    } else if (session_->edit_mode == 3) {
      const auto center = session_->rotate_origin ? Point{} : centroid(original_);
      const double angle = std::atan2(point.y - center.y, point.x - center.x) -
        std::atan2(anchor_.y - center.y, anchor_.x - center.x);
      working_ = nav2_collision_monitor_editor::transform(original_, {}, angle, 1, center);
    } else if (vertex_ >= 0 && vertex_ < static_cast<int>(working_.size())) {
      working_[vertex_] = point;
    }
    session_->setPreviewGeometry(working_);
  }
  if (dragging_ && event.leftUp()) {
    finish();
  }
  return Render;
}
int EditorTool::processKeyEvent(QKeyEvent *event, rviz_common::RenderPanel *)
{
  if (!session_) {
    return 0;
  }
  if (event->key() == Qt::Key_Escape) {
    cancel();
    return Render;
  }
  if (session_->usesApproachFootprint(session_->zone)) {
    return 0;
  }
  if (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
    finish();
    return Render;
  }
  if (event->key() == Qt::Key_Delete && session_->vertex >= 0) {
    auto points = session_->geometry();
    if (session_->vertex < static_cast<int>(points.size())) {
      points.erase(points.begin() + session_->vertex);
      session_->setGeometry(points);
    }
    return Render;
  }
  return 0;
}
}  // namespace nav2_collision_monitor_editor
PLUGINLIB_EXPORT_CLASS(nav2_collision_monitor_editor::EditorTool, rviz_common::Tool)
