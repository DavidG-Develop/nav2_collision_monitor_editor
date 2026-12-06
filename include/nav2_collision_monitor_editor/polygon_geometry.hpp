#ifndef NAV2_COLLISION_MONITOR_EDITOR__POLYGON_GEOMETRY_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__POLYGON_GEOMETRY_HPP_
#include <string>
#include <vector>

#include "nav2_collision_monitor_editor/configuration_model.hpp"


namespace nav2_collision_monitor_editor
{
double signedArea(const Polygon & polygon);
bool contains(const Polygon & polygon, Point point);
bool hasDuplicates(const Polygon & polygon, double tolerance = 1e-9);
bool selfIntersects(const Polygon & polygon);
std::vector<std::string> geometryErrors(const Polygon & polygon);
Point centroid(const Polygon & polygon);
Polygon transform(
  const Polygon & polygon, Point translation, double yaw, double scale = 1.0,
  Point pivot = {});
Polygon mirror(const Polygon & polygon, bool across_x);
Polygon regularPolygon(std::size_t vertices, double radius);
Polygon readFootprint(const YAML::Node & value);
Polygon boundingRectangle(const Polygon & polygon);
Polygon convexHull(const Polygon & polygon);
std::vector<Polygon> offsetPolygon(const Polygon & polygon, double margin);
double enclosingRadius(const Polygon & polygon);
double edgeDistance(Point point, Point a, Point b);
std::vector<Point> triangulate(const Polygon & polygon);
std::vector<Polygon> approachMotionPreview(
  const Polygon & footprint, const Velocity & velocity, double horizon, double time_step,
  std::size_t max_samples = 4);
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__POLYGON_GEOMETRY_HPP_
