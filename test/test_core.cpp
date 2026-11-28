#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>

#include "gtest/gtest.h"
#include "nav2_collision_monitor_editor/compatibility.hpp"
#include "nav2_collision_monitor_editor/configuration_model.hpp"
#include "nav2_collision_monitor_editor/configuration_validator.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "nav2_collision_monitor_editor/velocity_polygon_evaluator.hpp"
#include "nav2_collision_monitor_editor/yaml_handler.hpp"

namespace cm = nav2_collision_monitor_editor;
namespace
{
cm::Polygon square() {return {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};}
YAML::Node entry(double low, double high, double theta_low = -1, double theta_high = 1)
{
  YAML::Node node;
  node["linear_min"] = cm::doubleNode(low);
  node["linear_max"] = cm::doubleNode(high);
  node["theta_min"] = cm::doubleNode(theta_low);
  node["theta_max"] = cm::doubleNode(theta_high);
  node["points"] = cm::writePoints(square());
  return node;
}
YAML::Node velocityZone(bool holonomic = false)
{
  YAML::Node node;
  node["type"] = "velocity_polygon";
  node["action_type"] = "stop";
  node["holonomic"] = holonomic;
  node["velocity_polygons"] = std::vector<std::string>{"forward", "reverse", "fallback"};
  node["forward"] = entry(0.1, 1.0);
  node["reverse"] = entry(-1.0, -0.1);
  node["fallback"] = entry(-2.0, 2.0, -2, 2);
  return node;
}
cm::Configuration validConfig()
{
  auto config = cm::Configuration::parse(
      R"(robot1:
  collision_monitor:
    ros__parameters:
      base_frame_id: robot_base
      polygons: [Stop]
      observation_sources: [laser]
      Stop:
        type: polygon
        action_type: stop
        points: "[[-1,-1],[1,-1],[1,1],[-1,1]]"
      laser:
        type: scan
        topic: /robot1/scan
other:
  ros__parameters:
    opaque: "123"
    order: [z, y, x]
    custom: true
)");
  return config;
}
bool issueAt(const std::vector<cm::ValidationResult> & results, const std::string & path)
{
  return std::any_of(results.begin(), results.end(),
           [&](const auto & r) {return r.path == path;});
}
}  // namespace
TEST(Geometry, AreaAndContainment) {
  EXPECT_DOUBLE_EQ(cm::signedArea(square()), 4.0);
  EXPECT_TRUE(cm::contains(square(), {0, 0}));
  EXPECT_TRUE(cm::contains(square(), {1, 0}));
  EXPECT_FALSE(cm::contains(square(), {2, 0}));
}
TEST(Geometry, DuplicateAndDegenerateVertices) {
  auto polygon = square();
  polygon.push_back(polygon.front());
  EXPECT_TRUE(cm::hasDuplicates(polygon));
  EXPECT_FALSE(cm::geometryErrors(polygon).empty());
  EXPECT_FALSE(cm::geometryErrors({{0, 0}, {1, 0}, {2, 0}}).empty());
}
TEST(Geometry, CrossingsAndTouching) {
  EXPECT_TRUE(cm::selfIntersects({{0, 0}, {2, 2}, {0, 2}, {2, 0}}));
  EXPECT_FALSE(cm::selfIntersects(square()));
  EXPECT_TRUE(cm::selfIntersects({{0, 0}, {2, 0}, {1, 0}, {1, 1}}));
}
TEST(Geometry, FiniteCoordinates) {
  auto polygon = square();
  polygon[0].x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(cm::geometryErrors(polygon).empty());
}
TEST(Geometry, TransformInNonIdentityFrame) {
  auto points = cm::transform({{1, 0}}, {3, 2}, std::acos(-1.0) / 2);
  EXPECT_NEAR(points[0].x, 3, 1e-9);
  EXPECT_NEAR(points[0].y, 3, 1e-9);
  points = cm::transform({{2, 1}}, {}, std::acos(-1.0), 2, {1, 1});
  EXPECT_NEAR(points[0].x, -1, 1e-9);
  EXPECT_NEAR(points[0].y, 1, 1e-9);
}
TEST(Geometry, OffsetExpandsAndShrinks) {
  auto expanded = cm::offsetPolygon(square(), 0.2);
  ASSERT_EQ(expanded.size(), 1u);
  EXPECT_GT(std::abs(cm::signedArea(expanded.front())), 4);
  auto shrunk = cm::offsetPolygon(square(), -0.2);
  ASSERT_EQ(shrunk.size(), 1u);
  EXPECT_NEAR(std::abs(cm::signedArea(shrunk.front())), 2.56, 1e-5);
  EXPECT_TRUE(cm::offsetPolygon(square(), -3).empty());
}
TEST(Geometry, InvalidOffsetRejected) {
  EXPECT_THROW(cm::offsetPolygon({{0, 0}}, 0.2), std::runtime_error);
}
TEST(Geometry, EditingAndConcaveTriangulation) {
  auto polygon = cm::mirror(square(), true);
  EXPECT_DOUBLE_EQ(cm::signedArea(polygon), -4);
  std::reverse(polygon.begin(), polygon.end());
  EXPECT_DOUBLE_EQ(cm::signedArea(polygon), 4);
  cm::Polygon concave{{0, 0}, {2, 0}, {2, 1}, {1, 0.4}, {0, 1}};
  auto triangles = cm::triangulate(concave);
  ASSERT_EQ(triangles.size(), 9u);
  double area = 0;
  for (std::size_t i = 0; i < triangles.size(); i += 3) {
    area += cm::signedArea({triangles[i], triangles[i + 1], triangles[i + 2]});
  }
  EXPECT_NEAR(area, cm::signedArea(concave), 1e-9);
  EXPECT_NEAR(std::abs(cm::signedArea(cm::boundingRectangle(concave))), 2, 1e-9);
  EXPECT_GT(std::abs(cm::signedArea(cm::convexHull(concave))), std::abs(cm::signedArea(concave)));
  EXPECT_NEAR(cm::edgeDistance({0.5, 1}, {0, 0}, {1, 0}), 1, 1e-9);
}
TEST(Geometry, RegularPolygonAndEnclosingCircle) {
  EXPECT_EQ(cm::regularPolygon(5, 1).size(), 5u);
  EXPECT_THROW(cm::regularPolygon(2, 1), std::runtime_error);
  EXPECT_NEAR(cm::enclosingRadius(square()), std::sqrt(2.0), 1e-9);
}
TEST(Velocity, ForwardReverseAndPriority) {
  const auto zone = velocityZone();
  auto result = cm::evaluateVelocity(zone, {0.5, 0, 0}, cm::Distribution::Jazzy);
  EXPECT_EQ(result.selected, "forward");
  ASSERT_EQ(result.matches.size(), 2u);
  EXPECT_EQ(result.matches[1], "fallback");
  EXPECT_EQ(cm::evaluateVelocity(zone, {-0.5, 0, 0}, cm::Distribution::Jazzy).selected,
            "reverse");
}
TEST(Velocity, StationaryRotationAndInclusiveBoundaries) {
  const auto zone = velocityZone();
  EXPECT_EQ(cm::evaluateVelocity(zone, {}, cm::Distribution::Jazzy).selected, "fallback");
  EXPECT_EQ(cm::evaluateVelocity(zone, {0, 0, 2}, cm::Distribution::Jazzy).selected, "fallback");
  EXPECT_EQ(cm::evaluateVelocity(zone, {0.1, 10, -1}, cm::Distribution::Jazzy).selected,
            "forward");
  EXPECT_EQ(cm::evaluateVelocity(zone, {1, 0, 1}, cm::Distribution::Jazzy).selected, "forward");
}
TEST(Velocity, JazzyRetainsPreviousButLyricalRollingClear) {
  const auto zone = velocityZone();
  auto jazzy = cm::evaluateVelocity(zone, {10, 0, 0}, cm::Distribution::Jazzy, "forward");
  EXPECT_TRUE(jazzy.retained);
  EXPECT_EQ(jazzy.selected, "forward");
  EXPECT_TRUE(jazzy.matches.empty());
  EXPECT_FALSE(cm::evaluateVelocity(zone, {10, 0, 0}, cm::Distribution::Jazzy).selected);
  EXPECT_FALSE(
      cm::evaluateVelocity(zone, {10, 0, 0}, cm::Distribution::Lyrical, "forward").selected);
  EXPECT_FALSE(
      cm::evaluateVelocity(zone, {10, 0, 0}, cm::Distribution::Rolling, "forward").selected);
}
TEST(Velocity, HolonomicMagnitudeAndDirection) {
  auto zone = velocityZone(true);
  zone["forward"]["direction_start_angle"] = 0.0;
  zone["forward"]["direction_end_angle"] = std::acos(-1.0) / 2;
  EXPECT_EQ(cm::evaluateVelocity(zone, {0.3, 0.4, 0}, cm::Distribution::Jazzy).selected,
            "forward");
  EXPECT_EQ(cm::evaluateVelocity(zone, {-0.3, 0.4, 0}, cm::Distribution::Jazzy).selected,
            "fallback");
  EXPECT_NEAR(cm::evaluateVelocity(zone, {0.3, 0.4, 0}, cm::Distribution::Jazzy).speed, 0.5,
              1e-10);
}
TEST(Velocity, WrappedAnglesAndRestDirection) {
  auto range = entry(0, 1);
  range["direction_start_angle"] = 2.5;
  range["direction_end_angle"] = -2.5;
  EXPECT_TRUE(cm::velocityMatches(range, true, {-0.5, 0, 0}));
  EXPECT_FALSE(cm::velocityMatches(range, true, {0.5, 0, 0}));
  EXPECT_FALSE(cm::velocityMatches(range, true, {}));
  range["direction_start_angle"] = 0.0;
  range["direction_end_angle"] = 0.1;
  EXPECT_TRUE(cm::velocityMatches(range, true, {}));
}
TEST(Velocity, InvalidOrMissingRangesNeverMatch) {
  auto range = entry(0, 1);
  range.remove("theta_min");
  EXPECT_FALSE(cm::velocityMatches(range, false, {}));
  EXPECT_FALSE(cm::velocityMatches(entry(0, 1), false, {NAN, 0, 0}));
}
TEST(Coverage, DetectsNarrowGapBoundariesAndShadow) {
  auto zone = velocityZone();
  zone["velocity_polygons"] = std::vector<std::string>{"forward", "reverse"};
  auto coverage = cm::analyzeCoverage(zone);
  EXPECT_GT(coverage.uncovered, 0u);
  EXPECT_FALSE(coverage.stationary);
  EXPECT_TRUE(coverage.uncovered_example);
  zone["velocity_polygons"] = std::vector<std::string>{"fallback", "forward", "reverse"};
  coverage = cm::analyzeCoverage(zone);
  EXPECT_EQ(coverage.uncovered, 0u);
  EXPECT_EQ(coverage.shadowed.size(), 2u);
  EXPECT_GT(coverage.overlapping, 0u);
}
TEST(Coverage, HolonomicAndUnreachableRanges) {
  auto zone = velocityZone(true);
  auto coverage = cm::analyzeCoverage(zone);
  EXPECT_EQ(coverage.uncovered, 0u);
  EXPECT_TRUE(coverage.stationary);
  EXPECT_EQ(coverage.unreachable, std::vector<std::string>{"reverse"});
}
TEST(Yaml, RoundtripNamespacesAndUnknowns) {
  auto config = validConfig();
  auto output = cm::Configuration::parse(config.serialize());
  EXPECT_EQ(output.selected(), config.selected());
  EXPECT_EQ(output.sectionName(), "/robot1/collision_monitor");
  EXPECT_EQ(output.root()["other"]["ros__parameters"]["opaque"].Tag(), "!");
  EXPECT_EQ(output.root()["other"]["ros__parameters"]["order"][0].as<std::string>(), "z");
  EXPECT_TRUE(output.root()["other"]["ros__parameters"]["custom"].as<bool>());
  cm::setParameter(output.parameters(), "custom_plugin.foo", YAML::Node(4));
  EXPECT_EQ(cm::parameter(output.parameters(), "custom_plugin.foo").as<int>(), 4);
}
TEST(Yaml, FullyQualifiedWildcardsAndSectionSelection) {
  auto c = cm::Configuration::parse(
      "/**:\n  ros__parameters:\n    use_sim_time: false\n/robot/nav/monitor:\n  "
      "ros__parameters:\n    polygons: [z]\n");
  ASSERT_EQ(c.sections().size(), 2u);
  EXPECT_EQ(c.selected()[0], "/robot/nav/monitor");
  c.select(c.sections()[0]);
  EXPECT_TRUE(c.serialize(true).find("/**") != std::string::npos);
  EXPECT_TRUE(c.serialize(true).find("/robot/nav/monitor") == std::string::npos);
}
TEST(Yaml, DeepCopiesAndDottedParameters) {
  auto c = validConfig();
  auto copy = c;
  cm::setParameter(copy.parameters(), "Stop.min_points", YAML::Node(9));
  EXPECT_FALSE(cm::parameter(c.parameters(), "Stop.min_points"));
  auto dotted = YAML::Load("Stop.min_points: 3");
  cm::setParameter(dotted, "Stop.min_points", YAML::Node(5));
  EXPECT_EQ(dotted["Stop.min_points"].as<int>(), 5);
}
TEST(Yaml, PreserveSubstitutionsAndTypedArrays) {
  auto c = cm::Configuration::parse(
      "m:\n  ros__parameters:\n    base_frame_id: $(var base_frame)\n    ints: [1, 2]\n    "
      "floats: [1.0, 2.0]\n    boolean: false\n");
  auto out = cm::Configuration::parse(c.serialize());
  EXPECT_EQ(out.parameters()["base_frame_id"].Scalar(), "$(var base_frame)");
  EXPECT_EQ(out.parameters()["floats"][0].Scalar(), "1.0");
  EXPECT_EQ(out.parameters()["ints"][0].Scalar(), "1");
}
TEST(Yaml, InvalidInputAndGeometry) {
  EXPECT_THROW(cm::Configuration::parse("x: ["), YAML::Exception);
  EXPECT_THROW(cm::Configuration::parse("[]"), std::runtime_error);
  EXPECT_THROW(cm::Configuration::parse("x: 2"), std::runtime_error);
  EXPECT_THROW(cm::readPoints(YAML::Node("[[1,2,3]]")), std::runtime_error);
}
TEST(Yaml, RejectsAmbiguousOrCyclicDocuments) {
  EXPECT_THROW(cm::Configuration::parse("m:\n  ros__parameters:\n    x: 1\n    x: 2\n"),
               std::runtime_error);
  EXPECT_THROW(cm::Configuration::parse("m:\n  ros__parameters: &loop\n    nested: *loop\n"),
               std::runtime_error);
  EXPECT_THROW(cm::Configuration::parse("m:\n  ros__parameters:\n    <<: {a: 1}\n"),
               std::runtime_error);
  EXPECT_THROW(cm::Configuration::parse("m: {}\n---\nn: {}\n"), std::runtime_error);
}
TEST(Yaml, NumericLookingStringsRetainRosType) {
  auto c = cm::Configuration::parse(
      "m:\n  ros__parameters:\n"
      "    text: '001'\n    bool_text: 'true'\n    integer: 1\n    real: 1.0\n");
  auto out = cm::Configuration::parse(c.serialize());
  EXPECT_EQ(out.parameters()["text"].Tag(), "!");
  EXPECT_EQ(out.parameters()["bool_text"].Tag(), "!");
  EXPECT_EQ(out.parameters()["integer"].Scalar(), "1");
  EXPECT_EQ(out.parameters()["real"].Scalar(), "1.0");
}
TEST(Yaml, NativeDottedZoneParametersAreEditable) {
  auto config = cm::Configuration::parse(
      "m:\n  ros__parameters:\n    polygons: [Stop]\n"
      "    Stop.type: polygon\n    Stop.action_type: stop\n    Stop.min_points: 4\n");
  auto zone = cm::parameter(config.parameters(), "Stop");
  EXPECT_EQ(cm::stringValue(zone, "action_type"), "stop");
  cm::setParameter(zone, "min_points", YAML::Node(8));
  auto out = cm::Configuration::parse(config.serialize());
  EXPECT_DOUBLE_EQ(cm::numberValue(out.parameters(), "Stop.min_points"), 8);
}
TEST(Validation, MalformedSourceSubsetProducesIssueInsteadOfThrowing) {
  auto c = validConfig();
  cm::setParameter(c.parameters(), "Stop.sources_names", YAML::Load("[{bad: map}]"));
  EXPECT_NO_THROW(cm::validate(c));
  EXPECT_TRUE(cm::hasErrors(cm::validate(c)));
  cm::setParameter(c.parameters(), "base_frame_id", YAML::Node(123));
  EXPECT_TRUE(issueAt(cm::validate(c), "base_frame_id"));
}
TEST(Yaml, AtomicWriteNeverOverwritesWithoutConsent) {
  auto path = std::filesystem::temp_directory_path() /
    ("collision_editor_" + std::to_string(getpid()) + ".yaml");
  std::filesystem::remove(path);
  auto c = validConfig();
  cm::saveYaml(c, path);
  EXPECT_THROW(cm::saveYaml(c, path), std::system_error);
  cm::saveYaml(c, path, false, true);
  EXPECT_EQ(cm::loadYaml(path).serialize(), c.serialize());
  std::filesystem::remove(path);
}
TEST(Yaml, ParameterDiffHandlesNestedAndDottedKeys) {
  auto diff =
    cm::parameterDiff(YAML::Load("a.b: 1\nold: true"), YAML::Load("a:\n  b: 2\nnew: false"));
  EXPECT_EQ(diff.size(), 3u);
  EXPECT_TRUE(std::any_of(diff.begin(), diff.end(), [](const auto & line) {
      return line.find("<absent>") != std::string::npos;
  }));
}
TEST(Validation, ValidConfiguration) {
  auto c = validConfig();
  EXPECT_FALSE(cm::hasErrors(cm::validate(c)));
}
TEST(Validation, StaticParserRejectsTriangleAcrossTargets) {
  auto c = validConfig();
  cm::setParameter(c.parameters(), "Stop.points", cm::writePoints({{0, 0}, {1, 0}, {0, 1}}));
  for (auto target :
    {cm::Distribution::Jazzy, cm::Distribution::Lyrical, cm::Distribution::Rolling})
  {
    c.target = target;
    EXPECT_TRUE(issueAt(cm::validate(c), "Stop.points"));
  }
}
TEST(Validation, TypesTimeoutsFeedbackAndSources) {
  auto c = validConfig();
  auto p = c.parameters();
  cm::setParameter(p, "Stop.min_points", YAML::Node(0));
  cm::setParameter(p, "source_timeout", YAML::Node(-1.0));
  cm::setParameter(p, "cmd_vel_in_topic", YAML::Node("loop"));
  cm::setParameter(p, "cmd_vel_out_topic", YAML::Node("loop"));
  cm::setParameter(p, "laser.type", YAML::Node("invented"));
  auto results = cm::validate(c);
  EXPECT_TRUE(cm::hasErrors(results));
  EXPECT_TRUE(issueAt(results, "Stop.min_points"));
  EXPECT_TRUE(issueAt(results, "source_timeout"));
  EXPECT_TRUE(issueAt(results, "cmd_vel_out_topic"));
  EXPECT_TRUE(issueAt(results, "laser.type"));
}
TEST(Validation, DistributionSpecificParametersArePreserved) {
  auto c = validConfig();
  cm::setParameter(c.parameters(), "Stop.trigger_consecutive_points", YAML::Node(2));
  EXPECT_TRUE(issueAt(cm::validate(c), "Stop.trigger_consecutive_points"));
  c.target = cm::Distribution::Lyrical;
  EXPECT_FALSE(issueAt(cm::validate(c), "Stop.trigger_consecutive_points"));
  EXPECT_EQ(cm::parameter(c.parameters(), "Stop.trigger_consecutive_points").as<int>(), 2);
}
TEST(Validation, InvalidVelocityRangesAndCoverage) {
  auto c = validConfig();
  auto zone = velocityZone();
  zone["forward"]["linear_min"] = 5.0;
  cm::setParameter(c.parameters(), "Stop", zone);
  EXPECT_TRUE(issueAt(cm::validate(c), "Stop.forward.linear_min"));
}
TEST(Compatibility, NativeDefaultsAndNoInventedFallback) {
  EXPECT_TRUE(cm::capabilities(cm::Distribution::Jazzy).retain_unmatched);
  EXPECT_FALSE(cm::capabilities(cm::Distribution::Rolling).retain_unmatched);
  YAML::Node node(YAML::NodeType::Map);
  cm::applyDefaults(node, cm::nodeFields(cm::Distribution::Jazzy));
  EXPECT_DOUBLE_EQ(node["source_timeout"].as<double>(), 2.0);
  EXPECT_EQ(node["base_frame_id"].as<std::string>(), "base_footprint");
  EXPECT_FALSE(node["enable_stamped_cmd_vel"].as<bool>());
  EXPECT_FALSE(cm::parameter(node, "polygons"));
  YAML::Node source; source["type"] = "scan";
  cm::applyDefaults(source, cm::sourceFields(cm::Distribution::Jazzy, source));
  EXPECT_FALSE(cm::parameter(source, "source_timeout"));
}
