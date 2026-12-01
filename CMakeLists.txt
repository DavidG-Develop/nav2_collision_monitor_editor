cmake_minimum_required(VERSION 3.16)
project(nav2_collision_monitor_editor VERSION 0.1.0)

find_package(ament_cmake REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

# RViz's exported ABI is authoritative, including when both Qt majors are installed.
get_target_property(rviz_links rviz_common::rviz_common INTERFACE_LINK_LIBRARIES)
if(rviz_links MATCHES "Qt6::")
  set(EDITOR_QT_MAJOR 6)
elseif(rviz_links MATCHES "Qt5::")
  set(EDITOR_QT_MAJOR 5)
else()
  message(FATAL_ERROR "Cannot determine installed RViz Qt ABI from exported targets: ${rviz_links}")
endif()
find_package(Qt${EDITOR_QT_MAJOR} REQUIRED COMPONENTS Widgets)
message(STATUS "Collision Monitor Editor: using RViz Qt${EDITOR_QT_MAJOR} ABI")
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOMOC_COMPILER_PREDEFINES OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

add_library(editor_core SHARED
  src/core/configuration_model.cpp src/core/compatibility.cpp
  src/core/polygon_geometry.cpp src/core/velocity_polygon_evaluator.cpp
  src/core/configuration_validator.cpp src/core/yaml_handler.cpp)
target_compile_features(editor_core PUBLIC cxx_std_17)
target_include_directories(editor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(editor_core PUBLIC yaml-cpp::yaml-cpp Boost::headers)

add_library(editor_ros SHARED src/ros/ros_interface.cpp)
target_link_libraries(editor_ros PUBLIC editor_core rclcpp::rclcpp Threads::Threads
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${rosgraph_msgs_TARGETS} ${nav2_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS} ${rcl_interfaces_TARGETS})

add_library(editor_plugins SHARED
  include/${PROJECT_NAME}/editor_panel.hpp include/${PROJECT_NAME}/editor_tool.hpp
  include/${PROJECT_NAME}/editor_display.hpp include/${PROJECT_NAME}/editor_session.hpp
  src/widgets/editor_session.cpp src/widgets/editor_widgets.cpp
  src/rviz/editor_panel.cpp src/rviz/editor_display.cpp src/rviz/editor_tool.cpp)
target_compile_definitions(editor_plugins PRIVATE
  NAV2_EDITOR_BUILD_ROS_DISTRO="$ENV{ROS_DISTRO}")
target_link_libraries(editor_plugins PUBLIC editor_ros rviz_common::rviz_common
  rviz_rendering::rviz_rendering pluginlib::pluginlib Qt${EDITOR_QT_MAJOR}::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

add_library(editor_demo SHARED src/ros/demo_environment.cpp)
target_include_directories(editor_demo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(editor_demo PUBLIC cxx_std_17)
target_link_libraries(editor_demo PUBLIC rclcpp::rclcpp rclcpp_components::component
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})
rclcpp_components_register_node(editor_demo
  PLUGIN "nav2_collision_monitor_editor::DemoEnvironment"
  EXECUTABLE demo_environment)

foreach(target editor_core editor_ros editor_plugins editor_demo)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
install(TARGETS editor_core editor_ros editor_plugins editor_demo
  EXPORT export_editor ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch docs DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md CHANGELOG.rst DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core editor_core)
  ament_add_gtest(test_ros test/test_ros.cpp TIMEOUT 90)
  target_link_libraries(test_ros editor_ros)
  set_tests_properties(test_ros PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=194")
  ament_add_gtest(test_plugins test/test_plugins.cpp)
  target_link_libraries(test_plugins editor_plugins)
  set_tests_properties(test_plugins PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
  find_package(ament_lint_auto REQUIRED)
  # Workspace instructions prohibit source license headers; the Apache LICENSE is installed.
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS -legal/copyright)
endif()
ament_export_targets(export_editor HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components geometry_msgs sensor_msgs rosgraph_msgs nav2_msgs lifecycle_msgs
  rcl_interfaces rviz_common rviz_rendering pluginlib yaml_cpp_vendor yaml-cpp Boost Threads)
ament_package()
