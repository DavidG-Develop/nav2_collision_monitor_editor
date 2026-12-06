#include "nav2_collision_monitor_editor/polygon_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "boost/geometry.hpp"
#include "boost/geometry/geometries/geometries.hpp"


namespace nav2_collision_monitor_editor
{
namespace
{
namespace bg = boost::geometry;
using BPoint = bg::model::d2::point_xy<double>;
using BPolygon = bg::model::polygon<BPoint>;
BPolygon converted(const Polygon & polygon)
{
  BPolygon result;
  for (auto p : polygon) {
    bg::append(result.outer(), BPoint(p.x, p.y));
  }
  bg::correct(result);
  return result;
}
Polygon converted(const BPolygon & polygon)
{
  Polygon result;
  for (std::size_t i = 0; i + 1 < polygon.outer().size(); ++i) {
    const auto & p = polygon.outer()[i];
    result.push_back({p.x(), p.y()});
  }
  return result;
}
double cross(Point a, Point b, Point c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
bool onSegment(Point p, Point a, Point b)
{
  return std::abs(cross(a, b, p)) < 1e-10 && p.x >= std::min(a.x, b.x) - 1e-10 &&
         p.x <= std::max(a.x, b.x) + 1e-10 && p.y >= std::min(a.y, b.y) - 1e-10 &&
         p.y <= std::max(a.y, b.y) + 1e-10;
}
bool intersects(Point a, Point b, Point c, Point d)
{
  return (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) ||
         onSegment(a, c, d) || onSegment(b, c, d) || onSegment(c, a, b) || onSegment(d, a, b);
}
}  // namespace
double signedArea(const Polygon & polygon)
{
  double sum = 0;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    auto a = polygon[i];
    auto b = polygon[(i + 1) % polygon.size()];
    sum += a.x * b.y - b.x * a.y;
  }
  return sum / 2.0;
}
bool contains(const Polygon & polygon, Point point)
{
  return polygon.size() >= 3 && bg::covered_by(BPoint(point.x, point.y), converted(polygon));
}
bool hasDuplicates(const Polygon & polygon, double tolerance)
{
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    for (std::size_t j = i + 1; j < polygon.size(); ++j) {
      if (std::hypot(polygon[i].x - polygon[j].x, polygon[i].y - polygon[j].y) <= tolerance) {
        return true;
      }
    }
  }
  return false;
}
bool selfIntersects(const Polygon & polygon)
{
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto next_i = (i + 1) % polygon.size();
    for (std::size_t j = i + 1; j < polygon.size(); ++j) {
      const auto next_j = (j + 1) % polygon.size();
      if (next_i == j || next_j == i) {
        continue;
      }
      if (intersects(polygon[i], polygon[next_i], polygon[j], polygon[next_j])) {
        return true;
      }
    }
  }
  return false;
}
std::vector<std::string> geometryErrors(const Polygon & polygon)
{
  std::vector<std::string> errors;
  if (polygon.size() < 3) {
    errors.emplace_back("At least three unique vertices are required");
  }
  for (auto p : polygon) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      errors.emplace_back("Coordinates must be finite");
      return errors;
    }
  }
  if (hasDuplicates(polygon)) {
    errors.emplace_back("Duplicate vertices or degenerate edges");
  }
  if (std::abs(signedArea(polygon)) < 1e-10) {
    errors.emplace_back("Polygon has zero area");
  }
  if (selfIntersects(polygon)) {
    errors.emplace_back("Polygon edges intersect");
  }
  return errors;
}
Point centroid(const Polygon & polygon)
{
  if (polygon.empty()) {
    return {};
  }
  BPoint point(0, 0);
  if (std::abs(signedArea(polygon)) > 1e-10) {
    bg::centroid(converted(polygon), point);
    return {point.x(), point.y()};
  }
  Point result;
  for (auto p : polygon) {
    result.x += p.x;
    result.y += p.y;
  }
  result.x /= polygon.size();
  result.y /= polygon.size();
  return result;
}
Polygon transform(
  const Polygon & polygon, Point translation, double yaw, double scale,
  Point pivot)
{
  Polygon result;
  for (auto p : polygon) {
    p.x -= pivot.x;
    p.y -= pivot.y;
    result.push_back(
      {pivot.x + translation.x + scale * (std::cos(yaw) * p.x - std::sin(yaw) * p.y),
        pivot.y + translation.y + scale * (std::sin(yaw) * p.x + std::cos(yaw) * p.y)});
  }
  return result;
}
Polygon mirror(const Polygon & polygon, bool across_x)
{
  auto result = polygon;
  for (auto & p : result) {
    if (across_x) {
      p.y = -p.y;
    } else {
      p.x = -p.x;
    }
  }
  return result;
}
Polygon regularPolygon(std::size_t vertices, double radius)
{
  if (vertices < 3 || vertices > 4096 || !std::isfinite(radius) || radius <= 0) {
    throw std::runtime_error(
        "Regular polygon requires 3..4096 vertices and positive finite radius");
  }
  Polygon result;
  for (std::size_t i = 0; i < vertices; ++i) {
    double a = 2 * std::acos(-1.0) * i / vertices;
    result.push_back({radius * std::cos(a), radius * std::sin(a)});
  }
  return result;
}
Polygon readFootprint(const YAML::Node & value)
{
  YAML::Node shape = value;
  if (value.IsMap()) {
    shape.reset(parameter(value, "footprint"));
    if (shape.IsScalar()) {shape.reset(YAML::Load(shape.as<std::string>()));}
    if (!shape || shape.IsNull() ||
      (shape.IsSequence() && shape.size() == 0))
    {
      shape.reset(parameter(value, "robot_radius"));
    }
  }
  if (shape.IsScalar()) {shape.reset(YAML::Load(shape.as<std::string>()));}
  if (!shape) {throw std::runtime_error("No footprint or robot_radius configured");}
  auto points = shape.IsScalar() ? regularPolygon(64, shape.as<double>()) : readPoints(shape);
  if (points.size() > 4096) {throw std::runtime_error("Footprint exceeds 4096 vertices");}
  const auto errors = geometryErrors(points);
  if (!errors.empty()) {throw std::runtime_error(errors.front());}
  return points;
}
Polygon boundingRectangle(const Polygon & polygon)
{
  if (polygon.empty()) {
    return {};
  }
  double min_x = polygon[0].x, max_x = min_x, min_y = polygon[0].y, max_y = min_y;
  for (auto p : polygon) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  return {{min_x, min_y}, {max_x, min_y}, {max_x, max_y}, {min_x, max_y}};
}
Polygon convexHull(const Polygon & polygon)
{
  BPolygon hull;
  bg::convex_hull(converted(polygon), hull);
  return converted(hull);
}
std::vector<Polygon> offsetPolygon(const Polygon & polygon, double margin)
{
  if (!geometryErrors(polygon).empty() || !std::isfinite(margin)) {
    throw std::runtime_error("Offset requires valid geometry and a finite margin");
  }
  bg::model::multi_polygon<BPolygon> output;
  bg::buffer(converted(polygon), output, bg::strategy::buffer::distance_symmetric<double>(margin),
             bg::strategy::buffer::side_straight(), bg::strategy::buffer::join_round(32),
             bg::strategy::buffer::end_round(32), bg::strategy::buffer::point_circle(32));
  std::vector<Polygon> result;
  for (const auto & poly : output) {
    if (!poly.inners().empty()) {
      throw std::runtime_error("Offset produced holes; cannot use one zone");
    }
    result.push_back(converted(poly));
  }
  return result;
}
double enclosingRadius(const Polygon & polygon)
{
  double radius = 0;
  for (auto p : polygon) {
    radius = std::max(radius, std::hypot(p.x, p.y));
  }
  return radius;
}
double edgeDistance(Point point, Point a, Point b)
{
  const double length = (b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y);
  const double t =
    length == 0 ?
    0 :
    std::clamp(((point.x - a.x) * (b.x - a.x) + (point.y - a.y) * (b.y - a.y)) / length,
                       0.0, 1.0);
  return std::hypot(point.x - a.x - t * (b.x - a.x), point.y - a.y - t * (b.y - a.y));
}
std::vector<Point> triangulate(const Polygon & polygon)
{
  if (!geometryErrors(polygon).empty()) {
    return {};
  }
  Polygon remaining = polygon;
  if (signedArea(remaining) < 0) {
    std::reverse(remaining.begin(), remaining.end());
  }
  Polygon triangles;
  while (remaining.size() > 3) {
    bool clipped = false;
    for (std::size_t i = 0; i < remaining.size(); ++i) {
      const auto prev = (i + remaining.size() - 1) % remaining.size();
      const auto next = (i + 1) % remaining.size();
      Polygon triangle{remaining[prev], remaining[i], remaining[next]};
      if (cross(triangle[0], triangle[1], triangle[2]) <= 1e-12) {
        continue;
      }
      bool occupied = false;
      for (std::size_t j = 0; j < remaining.size(); ++j) {
        if (j != prev && j != i && j != next && contains(triangle, remaining[j])) {
          occupied = true;
        }
      }
      if (occupied) {
        continue;
      }
      triangles.insert(triangles.end(), triangle.begin(), triangle.end());
      remaining.erase(remaining.begin() + i);
      clipped = true;
      break;
    }
    if (!clipped) {
      return {};
    }
  }
  triangles.insert(triangles.end(), remaining.begin(), remaining.end());
  return triangles;
}
std::vector<Polygon> approachMotionPreview(
  const Polygon & footprint, const Velocity & velocity, double horizon, double time_step,
  std::size_t max_samples)
{
  if (!std::isfinite(horizon) || horizon < 0 || !std::isfinite(time_step) || time_step <= 0 ||
    !std::isfinite(velocity.x) || !std::isfinite(velocity.y) || !std::isfinite(velocity.theta) ||
    max_samples == 0 || max_samples > 32)
  {
    throw std::invalid_argument("Invalid approach preview time, velocity, or sample limit");
  }
  if (footprint.size() > 512) {
    throw std::invalid_argument("Approach preview supports at most 512 footprint vertices");
  }
  if (footprint.empty() || (velocity.x == 0 && velocity.y == 0 && velocity.theta == 0)) {
    return {};
  }
  std::size_t steps = 0;
  // Match Nav2's inclusive loop: project by dt before evaluating each simulated pose.
  for (double time = 0; time <= horizon; time += time_step) {
    if (++steps > 4096) {
      throw std::invalid_argument("Approach preview omitted: more than 4096 simulation steps");
    }
  }
  const auto samples = std::min(max_samples, steps);
  std::vector<Polygon> result;
  result.reserve(samples);
  Point position{};
  double yaw = 0;
  auto projected_velocity = velocity;
  const double angle = velocity.theta * time_step;
  const double cosine = std::cos(angle), sine = std::sin(angle);
  for (std::size_t step = 1; step <= steps; ++step) {
    const auto previous_position = position;
    const double previous_yaw = yaw;
    const auto previous_velocity = projected_velocity;
    position.x += projected_velocity.x * time_step;
    position.y += projected_velocity.y * time_step;
    yaw += angle;
    const double vx = projected_velocity.x * cosine - projected_velocity.y * sine;
    projected_velocity.y = projected_velocity.x * sine + projected_velocity.y * cosine;
    projected_velocity.x = vx;
    const double next_sample = static_cast<double>((result.size() + 1) * steps) / samples;
    if (static_cast<double>(step) >= next_sample) {
      // Sample equal elapsed times within the upstream piecewise-linear pose projection.
      // Interpolate the rigid pose, never the footprint's shape or size.
      const double fraction = next_sample - static_cast<double>(step - 1);
      const Point sample_position{
        previous_position.x + previous_velocity.x * time_step * fraction,
        previous_position.y + previous_velocity.y * time_step * fraction};
      result.push_back(transform(footprint, sample_position, previous_yaw + angle * fraction));
    }
  }
  return result;
}
}  // namespace nav2_collision_monitor_editor
