#include <memory>

#include "QApplication"
#include "QPushButton"
#include "QTreeWidget"
#include "QTableWidget"
#include "QComboBox"
#include "gtest/gtest.h"
#include "nav2_collision_monitor_editor/editor_panel.hpp"
#include "nav2_collision_monitor_editor/editor_session.hpp"
#include "nav2_collision_monitor_editor/configuration_validator.hpp"
#include "pluginlib/class_loader.hpp"
#include "rviz_common/display.hpp"
#include "rviz_common/tool.hpp"


namespace cm = nav2_collision_monitor_editor;
TEST(Plugins, LoadAndDestroyRepeatedly)
{
  int argc = 1;
  char name[] = "editor_plugin_test";
  char * argv[]{name, nullptr};
  QApplication app(argc, argv);
  pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common", "rviz_common::Panel");
  pluginlib::ClassLoader<rviz_common::Display> displays("rviz_common", "rviz_common::Display");
  pluginlib::ClassLoader<rviz_common::Tool> tools("rviz_common", "rviz_common::Tool");
  for (int i = 0; i < 5; ++i) {
    auto panel = panels.createSharedInstance("nav2_collision_monitor_editor/EditorPanel");
    auto display = displays.createSharedInstance("nav2_collision_monitor_editor/EditorDisplay");
    auto tool = tools.createSharedInstance("nav2_collision_monitor_editor/EditorTool");
    ASSERT_NE(panel, nullptr);
    ASSERT_NE(display, nullptr);
    ASSERT_NE(tool, nullptr);
    rviz_common::Config config;
    panel->save(config);
    panel->load(config);
    app.processEvents();
    if (i == 0) {
      auto *session = panel->findChild<cm::EditorSession *>();
      ASSERT_NE(session, nullptr);
      auto buttons = panel->findChildren<QPushButton *>();
      for (auto *button : buttons) {
        if (button->text() == "+ Zone") {
          button->click(); break;
        }
      }
      app.processEvents();
      ASSERT_EQ(cm::identifiers(session->draft.parameters(), "polygons").size(), 1u);
      auto *coordinates = panel->findChild<QTableWidget *>("geometryTable");
      ASSERT_NE(coordinates, nullptr);
      ASSERT_EQ(coordinates->rowCount(), 4);
      coordinates->item(0, 0)->setText("0.75"); app.processEvents();
      EXPECT_DOUBLE_EQ(session->geometry()[0].x, 0.75);
      session->history.undo(); app.processEvents(); EXPECT_DOUBLE_EQ(session->geometry()[0].x, 0.5);
      auto *type = panel->findChild<QComboBox *>("zoneType"); ASSERT_NE(type, nullptr);
      type->setCurrentText("circle");
      for (auto *button : buttons) {
        if (button->text() == "+ Zone") {
          button->click(); break;
        }
      }
      app.processEvents();
      EXPECT_EQ(cm::stringValue(cm::parameter(session->draft.parameters(), session->zone), "type"),
        "circle");
      EXPECT_FALSE(coordinates->isEnabled());
      for (auto *button : buttons) {
        if (button->text() == "+ Source") {
          button->click(); break;
        }
      }
      app.processEvents();
      ASSERT_EQ(cm::identifiers(session->draft.parameters(), "observation_sources").size(), 1u);
      EXPECT_FALSE(cm::hasErrors(cm::validate(session->draft)));
    }
  }
}
TEST(Session, SnapshotsUndoRedoAndInstanceIsolation)
{
  cm::EditorSession first(nullptr, "one"), second(nullptr, "two");
  first.edit("Set frame", [](cm::Configuration & c)
    {cm::setParameter(c.parameters(), "base_frame_id", YAML::Node("my_base"));});
  EXPECT_EQ(first.baseFrame(), "my_base");
  EXPECT_EQ(second.baseFrame(), "base_footprint");
  first.history.undo();
  EXPECT_EQ(first.baseFrame(), "base_footprint");
  first.history.redo();
  EXPECT_EQ(first.baseFrame(), "my_base");
}
