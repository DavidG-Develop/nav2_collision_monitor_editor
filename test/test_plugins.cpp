#include <memory>

#include "QApplication"
#include "QPushButton"
#include "QTreeWidget"
#include "QTableWidget"
#include "QComboBox"
#include "QDoubleSpinBox"
#include "QCheckBox"
#include "QDialog"
#include "QDialogButtonBox"
#include "QPlainTextEdit"
#include "QScrollBar"
#include "QTextCursor"
#include "QMenu"
#include "QToolButton"
#include "QLineEdit"
#include "QFileDialog"
#include "QMessageBox"
#include "QTimer"
#include "QTabWidget"
#include "QTemporaryFile"
#include "QSlider"
#include "nav2_collision_monitor_editor/editor_widgets.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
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
    panel->setClassId("nav2_collision_monitor_editor/EditorPanel");
    auto *node_name = panel->findChild<QComboBox *>("monitorNode");
    ASSERT_NE(node_name, nullptr);
    EXPECT_EQ(node_name->currentText(), "/collision_monitor");
    rviz_common::Config config;
    panel->save(config);
    panel->load(config);
    app.processEvents();
    if (i == 0) {
      {
        QPlainTextEdit text;
        text.resize(240, 100);
        text.setLineWrapMode(QPlainTextEdit::NoWrap);
        QString content;
        for (int line = 0; line < 100; ++line) {
          content += QString("Line %1: a long diagnostic message for scrolling and selection\n")
            .arg(line);
        }
        text.setPlainText(content);
        text.show();
        app.processEvents();
        auto cursor = text.textCursor();
        cursor.setPosition(120);
        cursor.setPosition(135, QTextCursor::KeepAnchor);
        text.setTextCursor(cursor);
        text.verticalScrollBar()->setValue(text.verticalScrollBar()->maximum() / 2);
        text.horizontalScrollBar()->setValue(10);
        const int vertical = text.verticalScrollBar()->value();
        const int horizontal = text.horizontalScrollBar()->value();
        cm::updateReadOnlyText(&text, content + "Latest sample\n");
        app.processEvents();
        EXPECT_EQ(text.verticalScrollBar()->value(), vertical);
        EXPECT_EQ(text.horizontalScrollBar()->value(), horizontal);
        EXPECT_EQ(text.textCursor().anchor(), 120);
        EXPECT_EQ(text.textCursor().position(), 135);
        cm::updateReadOnlyText(&text, content + "Latest sample\n");
        app.processEvents();
        EXPECT_EQ(text.verticalScrollBar()->value(), vertical);
      }
      {
        cm::ParameterTable properties;
        YAML::Node values;
        values["transform_tolerance"] = cm::doubleNode(0.29999999999999999);
        int edits = 0;
        properties.edited = [&](const std::string & key, const YAML::Node & value) {
            ++edits;
            cm::setParameter(values, key, value);
          };
        properties.populate(values, {{"transform_tolerance", cm::ParameterType::Double,
            cm::doubleNode(0.3), "Tolerance", false}});
        EXPECT_EQ(properties.item(0, 1)->text(), "0.3");
        EXPECT_EQ(edits, 0);
        EXPECT_DOUBLE_EQ(values["transform_tolerance"].as<double>(), 0.29999999999999999);
        properties.item(0, 1)->setText("1");
        EXPECT_EQ(values["transform_tolerance"].Scalar(), "1.0");
        properties.options = [](const cm::Field &) {
            return std::vector<std::string>{"/scan", "/other_scan"};
          };
        values["topic"] = "/custom_not_discovered";
        properties.populate(values, {{"topic", cm::ParameterType::String,
            YAML::Node("scan"), "Source topic", false}});
        auto *topic = properties.findChild<QComboBox *>("parameterTopic");
        ASSERT_NE(topic, nullptr);
        EXPECT_EQ(topic->currentText(), "/custom_not_discovered");
        EXPECT_EQ(topic->count(), 2);
        topic->lineEdit()->setText("/typed_topic");
        QMetaObject::invokeMethod(topic->lineEdit(), "editingFinished", Qt::DirectConnection);
        EXPECT_EQ(values["topic"].as<std::string>(), "/typed_topic");
        YAML::Node zone;
        zone["type"] = "polygon"; zone["action_type"] = "stop";
        properties.edited = [&](const std::string & key, const YAML::Node & value) {
            cm::setParameter(zone, key, value);
          };
        properties.options = [](const cm::Field &) {
            return std::vector<std::string>{"scan", "cloud"};
          };
        properties.populate(zone, cm::zoneFields(cm::Distribution::Jazzy, zone, "Stop"));
        auto *sources_menu = properties.findChild<QToolButton *>("zoneSourceSelection");
        ASSERT_NE(sources_menu, nullptr);
        ASSERT_EQ(sources_menu->menu()->actions().size(), 2);
        sources_menu->menu()->actions().front()->trigger();
        EXPECT_EQ(cm::identifiers(zone, "sources_names"), std::vector<std::string>({"cloud"}));
      }
      auto *session = panel->findChild<cm::EditorSession *>();
      ASSERT_NE(session, nullptr);
      {
        auto *automatic = panel->findChild<QCheckBox *>("automaticFootprint");
        auto *show = panel->findChild<QCheckBox *>("showRobotFootprint");
        auto *topic = panel->findChild<QComboBox *>("footprintTopic");
        auto *manual = panel->findChild<QPlainTextEdit *>("manualFootprint");
        auto *frame = panel->findChild<QLineEdit *>("footprintFrame");
        auto *use = panel->findChild<QPushButton *>("useManualFootprint");
        ASSERT_NE(automatic, nullptr); ASSERT_NE(show, nullptr); ASSERT_NE(topic, nullptr);
        ASSERT_NE(manual, nullptr); ASSERT_NE(frame, nullptr); ASSERT_NE(use, nullptr);
        EXPECT_TRUE(automatic->isChecked());
        EXPECT_TRUE(show->isChecked());
        EXPECT_FALSE(topic->isEnabled());
        const auto before = session->draft.serialize();
        manual->setPlainText("[[0.4,0.3],[0.4,-0.3],[-0.4,-0.3],[-0.4,0.3]]");
        frame->setText("robot_base");
        use->click(); app.processEvents();
        EXPECT_FALSE(automatic->isChecked());
        ASSERT_TRUE(session->robotFootprint());
        EXPECT_EQ(session->robotFootprint()->frame, "robot_base");
        EXPECT_EQ(session->manual_footprint.size(), 4u);
        EXPECT_EQ(session->draft.serialize(), before);
        show->setChecked(false);
        EXPECT_FALSE(session->show_footprint);
        manual->setPlainText("-1");
        use->click();
        EXPECT_EQ(session->manual_footprint.size(), 4u);
        // Saving RViz preferences never embeds footprint input or geometry.
        rviz_common::Config saved;
        saved.mapSetValue("Class", "nav2_collision_monitor_editor/EditorPanel");
        saved.mapSetValue("Draft", "legacy configuration");
        saved.mapSetValue("ManualFootprint", manual->toPlainText());
        saved.mapSetValue("FootprintGeometry", "legacy footprint");
        panel->save(saved);
        for (const auto & key : {"Draft", "ExportBaseline", "SelectedSection", "ManualFootprint",
            "ManualFootprintActive", "FootprintGeometry", "FootprintTopic", "FootprintFrame",
            "AppliedFootprintFrame", "Colors"})
        {
          EXPECT_FALSE(saved.mapGetChild(key).isValid()) << key;
        }
        EXPECT_EQ(session->manual_footprint.size(), 4u);  // Saving does not discard current work.
        panel->load(saved); app.processEvents();
        EXPECT_TRUE(session->manual_footprint.empty());
        EXPECT_TRUE(manual->toPlainText().isEmpty());
        EXPECT_TRUE(frame->text().isEmpty());
        EXPECT_TRUE(topic->currentText().isEmpty());
        EXPECT_FALSE(session->show_footprint);  // Display preferences still persist.
        EXPECT_FALSE(automatic->isChecked());
        QString plugin_class;
        ASSERT_TRUE(saved.mapGetString("Class", &plugin_class));
        EXPECT_EQ(plugin_class, "nav2_collision_monitor_editor/EditorPanel");
        show->setChecked(true);
        automatic->setChecked(true);
        // Importing a full Nav2 file prefers its local costmap over the global costmap.
        QTemporaryFile yaml;
        ASSERT_TRUE(yaml.open());
        yaml.write(
          "collision_monitor:\n  ros__parameters:\n    base_frame_id: base_link\n"
          "    polygons: [Approach]\n    observation_sources: []\n"
          "    Approach: {type: polygon, action_type: approach, "
          "footprint_topic: local_costmap/published_footprint}\n"
          "local_costmap:\n  local_costmap:\n    ros__parameters: "
          "{robot_radius: 0.35, robot_base_frame: base_link, "
          "footprint: '[[0.3400000000123456, 0.28999999999999998], "
          "[0.34, -0.29], [-0.34, -0.29], [-0.34, 0.29]]'}\n"
          "global_costmap:\n  global_costmap:\n    ros__parameters: {robot_radius: 0.7}\n");
        yaml.flush();
        QTimer::singleShot(0, &app, [&]() {
            auto *dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
            if (dialog) {
              dialog->selectFile(yaml.fileName());
              QMetaObject::invokeMethod(dialog, "accept");
            }
        });
        for (auto *button : panel->findChildren<QPushButton *>()) {
          if (button->text() == "Import") {button->click(); break;}
        }
        app.processEvents();
        ASSERT_EQ(session->manual_footprint.size(), 4u);
        EXPECT_DOUBLE_EQ(session->manual_footprint.front().x, 0.3400000000123456);
        EXPECT_EQ(manual->toPlainText(),
          "[[0.34, 0.29], [0.34, -0.29], [-0.34, -0.29], [-0.34, 0.29]]");
        EXPECT_EQ(session->robotFootprint()->frame, "base_link");
        EXPECT_FALSE(automatic->isChecked());
        EXPECT_FALSE(cm::parameter(session->draft.parameters(), "footprint"));
        EXPECT_TRUE(session->usesOfflineApproachFootprint("Approach"));
        EXPECT_EQ(session->geometry().size(), 4u);
        auto *coordinates = panel->findChild<QTableWidget *>("geometryTable");
        ASSERT_NE(coordinates, nullptr);
        EXPECT_EQ(coordinates->rowCount(), 4);
        EXPECT_EQ(coordinates->editTriggers(), QAbstractItemView::NoEditTriggers);
        EXPECT_FALSE(cm::parameter(session->draft.parameters(), "Approach.points"));
        // Loading old RViz settings must ignore drafts, baselines, selections and footprints.
        const auto current = session->draft.serialize();
        const auto target = session->draft.target;
        rviz_common::Config legacy;
        panel->save(legacy);
        EXPECT_EQ(session->draft.serialize(), current);
        EXPECT_DOUBLE_EQ(session->manual_footprint.front().x, 0.3400000000123456);
        legacy.mapSetValue("Draft", QString::fromStdString(current));
        legacy.mapSetValue("ExportBaseline", "invalid old YAML is ignored too");
        legacy.mapSetValue("SelectedSection", "[old, section, ros__parameters]");
        legacy.mapSetValue("ManualFootprint", manual->toPlainText());
        legacy.mapSetValue("ManualFootprintActive", true);
        legacy.mapSetValue("FootprintGeometry", "[[0,0],[1,0],[0,1]]");
        legacy.mapSetValue("AppliedFootprintFrame", "base_link");
        legacy.mapSetValue("FootprintFrame", "base_link");
        legacy.mapSetValue("FootprintTopic", "/old_robot/footprint");
        panel->load(legacy); app.processEvents();
        EXPECT_TRUE(cm::identifiers(session->draft.parameters(), "polygons").empty());
        EXPECT_TRUE(cm::identifiers(session->draft.parameters(), "observation_sources").empty());
        EXPECT_EQ(session->draft.target, target);
        EXPECT_EQ(session->exportBaseline().serialize(), session->draft.serialize());
        EXPECT_EQ(session->history.count(), 0);
        EXPECT_TRUE(session->history.isClean());
        EXPECT_EQ(session->geometryOrigin(), "LOCAL");
        EXPECT_TRUE(session->manual_footprint.empty());
        EXPECT_TRUE(manual->toPlainText().isEmpty());
        EXPECT_TRUE(frame->text().isEmpty());
        EXPECT_TRUE(topic->currentText().isEmpty());
        EXPECT_TRUE(session->zone.empty());
        EXPECT_TRUE(session->approach_geometry.empty());
        // Re-saving a legacy config strips its embedded data as well.
        panel->save(legacy);
        EXPECT_FALSE(legacy.mapGetChild("Draft").isValid());
        EXPECT_FALSE(legacy.mapGetChild("FootprintGeometry").isValid());
        // Restore the empty draft before the existing editing checks.
        panel->load(config); app.processEvents();
      }
      {
        cm::EditorSession preview_session(nullptr, "vy_test");
        preview_session.zone = "VelocityZone";
        cm::setParameter(preview_session.draft.parameters(), "VelocityZone.type",
          YAML::Node("velocity_polygon"));
        cm::VelocityWidget preview(&preview_session);
        auto *coverage = preview.findChild<QCheckBox *>("showCoveragePlot");
        ASSERT_NE(coverage, nullptr);
        EXPECT_FALSE(coverage->isChecked());
        auto *vy = preview.findChild<QDoubleSpinBox *>("previewVy");
        auto *slider = preview.findChild<QSlider *>("previewVySlider");
        ASSERT_NE(vy, nullptr);
        ASSERT_NE(slider, nullptr);
        preview.refresh();
        EXPECT_TRUE(vy->isEnabled());
        EXPECT_TRUE(slider->isEnabled());
        EXPECT_FALSE(vy->toolTip().isEmpty());
        cm::setParameter(preview_session.draft.parameters(), "VelocityZone.holonomic",
          YAML::Node(true));
        preview.refresh();
        EXPECT_TRUE(vy->isEnabled());
        EXPECT_TRUE(slider->isEnabled());
        slider->setValue(30);
        EXPECT_DOUBLE_EQ(vy->value(), 0.3);
        EXPECT_DOUBLE_EQ(preview_session.velocity.y, 0.3);
        preview_session.velocity = {0.6, -0.4, 0.8};
        preview.refresh();
        for (auto *value : preview.findChildren<QDoubleSpinBox *>()) {
          if (value->objectName().startsWith("preview")) {
            auto *axis = preview.findChild<QSlider *>(value->objectName() + "Slider");
            ASSERT_NE(axis, nullptr);
            EXPECT_EQ(axis->value(), static_cast<int>(value->value() * 100));
          }
        }
        auto *zero = preview.findChild<QPushButton *>("zeroPreviewVelocity");
        ASSERT_NE(zero, nullptr);
        zero->click();
        EXPECT_DOUBLE_EQ(preview_session.velocity.x, 0);
        EXPECT_DOUBLE_EQ(preview_session.velocity.y, 0);
        EXPECT_DOUBLE_EQ(preview_session.velocity.theta, 0);
        for (const auto & axis : {"previewVx", "previewVy", "previewOmega"}) {
          auto *value = preview.findChild<QDoubleSpinBox *>(axis);
          auto *control = preview.findChild<QSlider *>(QString(axis) + "Slider");
          ASSERT_NE(value, nullptr);
          ASSERT_NE(control, nullptr);
          EXPECT_DOUBLE_EQ(value->value(), 0);
          EXPECT_EQ(control->value(), 0);
        }
        preview_session.zone = "StaticZone";
        cm::setParameter(preview_session.draft.parameters(), "StaticZone.type",
          YAML::Node("polygon"));
        preview.refresh();
        EXPECT_TRUE(vy->isEnabled());
        EXPECT_TRUE(slider->isEnabled());
        vy->setValue(-0.4);
        EXPECT_DOUBLE_EQ(preview_session.velocity.y, -0.4);
        preview_session.zone.clear();
        preview.refresh();
        EXPECT_TRUE(vy->isEnabled());
        EXPECT_TRUE(slider->isEnabled());
      }
      {
        cm::EditorSession approach(nullptr, "approach_ui");
        approach.zone = "Approach";
        cm::setParameter(approach.draft.parameters(), "polygons", YAML::Load("[Approach]"));
        cm::setParameter(approach.draft.parameters(), "Approach.type", YAML::Node("polygon"));
        cm::setParameter(approach.draft.parameters(), "Approach.action_type",
          YAML::Node("approach"));
        approach.approach_geometry["Approach"] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
        cm::GeometryWidget geometry(&approach);
        geometry.refresh();
        auto *table = geometry.findChild<QTableWidget *>("geometryTable");
        ASSERT_NE(table, nullptr);
        EXPECT_EQ(table->rowCount(), 4);
        EXPECT_EQ(table->editTriggers(), QAbstractItemView::NoEditTriggers);
      }
      auto buttons = panel->findChildren<QPushButton *>();
      for (auto *button : buttons) {
        if (button->text() == "+ Zone") {
          button->click(); break;
        }
      }
      app.processEvents();
      ASSERT_EQ(cm::identifiers(session->draft.parameters(), "polygons").size(), 1u);
      auto *zone_editor = panel->findChild<QDialog *>("zoneEditorDialog");
      auto *node_settings = panel->findChild<QDialog *>("nodeSettingsDialog");
      ASSERT_NE(zone_editor, nullptr);
      ASSERT_NE(node_settings, nullptr);
      EXPECT_FALSE(zone_editor->isVisible());
      EXPECT_FALSE(node_settings->isVisible());
      auto *edit_zone = panel->findChild<QPushButton *>("editZoneButton");
      ASSERT_NE(edit_zone, nullptr);
      edit_zone->click();
      app.processEvents();
      EXPECT_TRUE(zone_editor->isVisible());
      EXPECT_FALSE(zone_editor->isModal());
      EXPECT_NE(zone_editor->windowTitle().indexOf(QString::fromStdString(session->zone)), -1);
      auto *coordinates = panel->findChild<QTableWidget *>("geometryTable");
      ASSERT_NE(coordinates, nullptr);
      ASSERT_EQ(coordinates->rowCount(), 4);
      coordinates->item(0, 0)->setText("0.75"); app.processEvents();
      EXPECT_DOUBLE_EQ(session->geometry()[0].x, 0.75);
      EXPECT_DOUBLE_EQ(cm::readPoints(cm::parameter(session->draft.parameters(),
          session->zone + ".points"))[0].x, 0.5);
      auto *zone_buttons = panel->findChild<QDialogButtonBox *>("zoneEditorButtons");
      ASSERT_NE(zone_buttons, nullptr);
      zone_buttons->button(QDialogButtonBox::Save)->click(); app.processEvents();
      EXPECT_FALSE(zone_editor->isVisible());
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
      zone_editor->close();
      EXPECT_FALSE(zone_editor->isVisible());
      for (auto *button : buttons) {
        if (button->text() == "+ Source") {
          button->click(); break;
        }
      }
      app.processEvents();
      EXPECT_TRUE(cm::identifiers(session->draft.parameters(), "observation_sources").empty());
      auto *source_buttons = panel->findChild<QDialogButtonBox *>("sourceEditorButtons");
      ASSERT_NE(source_buttons, nullptr);
      source_buttons->button(QDialogButtonBox::Save)->click();
      app.processEvents();
      ASSERT_EQ(cm::identifiers(session->draft.parameters(), "observation_sources").size(), 1u);
      EXPECT_FALSE(cm::hasErrors(cm::validate(session->draft)));
      auto *source_editor = panel->findChild<QDialog *>("sourceEditorDialog");
      auto *rename_source = panel->findChild<QLineEdit *>("sourceRename");
      ASSERT_NE(source_editor, nullptr);
      ASSERT_NE(rename_source, nullptr);
      EXPECT_FALSE(rename_source->text().isEmpty());
      EXPECT_FALSE(rename_source->placeholderText().isEmpty());
      EXPECT_LT(rename_source->palette().color(QPalette::PlaceholderText).alpha(), 255);
      auto *source_edit = panel->findChild<QPushButton *>("editSourceButton");
      ASSERT_NE(source_edit, nullptr);
      source_edit->click(); app.processEvents();
      EXPECT_TRUE(source_editor->isVisible());
      EXPECT_GE(source_editor->width(), source_editor->minimumWidth());
      EXPECT_GE(source_editor->height(), source_editor->minimumHeight());
      EXPECT_GE(source_editor->minimumWidth(), 600);
      EXPECT_GE(source_editor->minimumHeight(), 400);
      source_editor->resize(source_editor->width() + 10, source_editor->height() + 10);
      const auto chosen_source_size = source_editor->size();
      EXPECT_NE(source_editor->findChild<QComboBox *>("parameterTopic"), nullptr);
      const auto original_source = cm::identifiers(session->draft.parameters(),
        "observation_sources").front();
      auto *source_properties = source_editor->findChild<QTableWidget *>();
      ASSERT_NE(source_properties, nullptr);
      auto *source_type = qobject_cast<QComboBox *>(source_properties->cellWidget(0, 1));
      ASSERT_NE(source_type, nullptr);
      source_type->setCurrentText("pointcloud");
      app.processEvents();
      EXPECT_EQ(cm::stringValue(cm::parameter(session->draft.parameters(), original_source),
        "type"),
        "scan");
      source_buttons->button(QDialogButtonBox::Cancel)->click();
      EXPECT_FALSE(source_editor->isVisible());
      EXPECT_EQ(cm::stringValue(cm::parameter(session->draft.parameters(), original_source),
        "type"),
        "scan");
      // Saving and renaming is one draft edit, including per-zone source references.
      const auto first_zone = cm::identifiers(session->draft.parameters(), "polygons").front();
      session->edit("Set source subset", [&](cm::Configuration & c) {
          cm::setParameter(c.parameters(), first_zone + ".sources_names",
            YAML::Node(std::vector<std::string>{original_source}));
      });
      app.processEvents();
      source_edit->click(); app.processEvents();
      EXPECT_EQ(source_editor->size(), chosen_source_size);
      rename_source->setText("RenamedSource");
      source_type = qobject_cast<QComboBox *>(source_properties->cellWidget(0, 1));
      ASSERT_NE(source_type, nullptr);
      source_type->setCurrentText("pointcloud");
      app.processEvents();
      source_buttons->button(QDialogButtonBox::Save)->click(); app.processEvents();
      EXPECT_FALSE(source_editor->isVisible());
      EXPECT_EQ(cm::identifiers(session->draft.parameters(), "observation_sources"),
        std::vector<std::string>{"RenamedSource"});
      EXPECT_EQ(cm::stringValue(cm::parameter(session->draft.parameters(), "RenamedSource"),
        "type"),
        "pointcloud");
      EXPECT_EQ(cm::identifiers(cm::parameter(session->draft.parameters(), first_zone),
        "sources_names"),
        std::vector<std::string>{"RenamedSource"});
      session->history.undo(); app.processEvents();
      EXPECT_EQ(cm::identifiers(session->draft.parameters(), "observation_sources"),
        std::vector<std::string>{original_source});
      for (auto *button : buttons) {
        if (button->text() == "+ Source") {button->click(); break;}
      }
      app.processEvents();
      EXPECT_TRUE(source_editor->isVisible());
      source_editor->close();
      EXPECT_EQ(cm::identifiers(session->draft.parameters(), "observation_sources"),
        std::vector<std::string>{original_source});
      auto *configuration_tree = panel->findChild<QTreeWidget *>("configurationTree");
      ASSERT_NE(configuration_tree, nullptr);
      EXPECT_EQ(configuration_tree->topLevelItemCount(), 2);
      EXPECT_NE(panel->findChild<QWidget *>("footprintPreview"), nullptr);
      const auto source_name = cm::identifiers(session->draft.parameters(),
        "observation_sources").front();
      session->edit("Incomplete source", [&](cm::Configuration & c) {
          cm::setParameter(c.parameters(), source_name + ".topic", YAML::Node(""));
      });
      app.processEvents();
      bool saw_warning = false, reached_file_dialog = false;
      QTimer::singleShot(0, &app, [&]() {
          auto *warning = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
          if (!warning) {return;}
          saw_warning = true;
          QTimer::singleShot(0, &app, [&]() {
            auto *dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
            if (dialog) {
              reached_file_dialog = true;
              dialog->reject();
            }
          });
          warning->button(QMessageBox::Save)->click();
      });
      for (auto *button : buttons) {
        if (button->text() == "Export") {button->click(); break;}
      }
      EXPECT_TRUE(saw_warning);
      EXPECT_TRUE(reached_file_dialog);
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

TEST(Session, LoadedNodeOriginTracksEditsUndoAndReload)
{
  cm::EditorSession session(nullptr, "origin");
  EXPECT_EQ(session.geometryOrigin(), "LOCAL");
  auto config = cm::Configuration::parse(
    "'/nav/collision_monitor':\n  ros__parameters:\n    polygons: [ActualZone]\n"
    "    base_frame_id: robot_base\n    ActualZone:\n      type: circle\n      radius: 0.7\n");
  session.loadNodeConfiguration(config, "/nav/collision_monitor");
  EXPECT_EQ(session.zone, "ActualZone");
  EXPECT_EQ(session.geometryOrigin(), "LOADED");
  EXPECT_NE(session.configurationStatus().find("/nav/collision_monitor"), std::string::npos);
  EXPECT_TRUE(session.history.isClean());
  session.edit("Resize", [](cm::Configuration & c) {
      cm::setParameter(c.parameters(), "ActualZone.radius", cm::doubleNode(0.9));
  });
  EXPECT_EQ(session.geometryOrigin(), "MODIFIED (not applied)");
  session.history.undo();
  EXPECT_EQ(session.geometryOrigin(), "LOADED");
  session.history.redo();
  EXPECT_EQ(session.geometryOrigin(), "MODIFIED (not applied)");
  session.loadNodeConfiguration(config, "/nav/collision_monitor");
  EXPECT_EQ(session.geometryOrigin(), "LOADED");
  EXPECT_DOUBLE_EQ(cm::numberValue(cm::parameter(session.draft.parameters(), "ActualZone"),
      "radius"), 0.7);
  session.clearNodeOrigin();
  EXPECT_EQ(session.geometryOrigin(), "LOCAL");
}

TEST(Session, DetectsSourcedDistributionForNewSessions)
{
  const bool was_set = qEnvironmentVariableIsSet("ROS_DISTRO");
  const auto previous = qgetenv("ROS_DISTRO");
  struct RestoreEnvironment
  {
    bool was_set;
    QByteArray previous;
    ~RestoreEnvironment()
    {
      if (was_set) {
        qputenv("ROS_DISTRO", previous);
      } else {
        qunsetenv("ROS_DISTRO");
      }
    }
  } restore{was_set, previous};
  for (const auto & entry : std::vector<std::pair<QByteArray, cm::Distribution>>{
    {"jazzy", cm::Distribution::Jazzy}, {"lyrical", cm::Distribution::Lyrical},
    {"rolling", cm::Distribution::Rolling}})
  {
    qputenv("ROS_DISTRO", entry.first);
    cm::EditorSession session(nullptr, "distro");
    EXPECT_EQ(session.draft.target, entry.second);
  }
}

TEST(Session, DragPreviewDoesNotChangeConfigurationOrUndoHistory)
{
  cm::EditorSession session(nullptr, "drag_preview");
  const auto before = session.draft.serialize();
  const auto revision = session.revision;
  int changes = 0, previews = 0;
  QObject::connect(&session, &cm::EditorSession::changed, [&]() {++changes;});
  QObject::connect(&session, &cm::EditorSession::previewChanged, [&]() {++previews;});
  for (int i = 0; i < 120; ++i) {
    session.setPreviewGeometry(cm::Polygon{{i * 0.001, 0}, {1, 0}, {1, 1}, {0, 1}});
  }
  EXPECT_EQ(changes, 0);
  EXPECT_EQ(previews, 120);
  EXPECT_EQ(session.revision, revision);
  EXPECT_EQ(session.draft.serialize(), before);
  EXPECT_EQ(session.history.count(), 0);
  session.setPreviewGeometry(std::nullopt);
  EXPECT_FALSE(session.preview_geometry.has_value());
  EXPECT_EQ(previews, 121);
}

TEST(Session, ApproachTopicsAndPerZoneModificationLabels)
{
  cm::EditorSession session(nullptr, "approach");
  const auto config = cm::Configuration::parse(
    "monitor:\n  ros__parameters:\n    base_frame_id: base\n"
    "    polygons: [Stop, Approach, OtherApproach]\n"
    "    Stop: {type: circle, action_type: stop, radius: 0.5}\n"
    "    Approach: {type: polygon, action_type: approach, footprint_topic: local/footprint}\n"
    "    OtherApproach: {type: polygon, action_type: approach, "
    "footprint_topic: /other/footprint}\n");
  session.loadNodeConfiguration(config, "/nav/monitor");
  EXPECT_EQ(session.geometryOrigin("Stop"), "LOADED");
  EXPECT_EQ(session.geometryOrigin("Approach"), "LOADED");
  EXPECT_EQ(session.approachFootprintTopics().at("Approach"), "local/footprint");
  EXPECT_EQ(session.approachFootprintTopics().at("OtherApproach"), "/other/footprint");
  session.zone = "Approach";
  session.approach_geometry["Approach"] = {{0.5, 0.3}, {0.5, -0.3}, {-0.4, -0.3}, {-0.4, 0.3}};
  ASSERT_EQ(session.geometry().size(), 4u);
  EXPECT_DOUBLE_EQ(session.geometry().front().x, 0.5);
  session.edit("Change stop radius", [](cm::Configuration & c) {
      cm::setParameter(c.parameters(), "Stop.radius", cm::doubleNode(0.7));
  });
  EXPECT_EQ(session.geometryOrigin("Stop"), "MODIFIED (not applied)");
  EXPECT_EQ(session.geometryOrigin("Approach"), "LOADED");
  EXPECT_EQ(session.geometryOrigin("OtherApproach"), "LOADED");
  session.history.undo();
  EXPECT_EQ(session.geometryOrigin("Stop"), "LOADED");
  session.edit("Static approach", [](cm::Configuration & c) {
      cm::setParameter(c.parameters(), "Approach.points",
        cm::writePoints({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}));
  });
  EXPECT_FALSE(session.usesApproachFootprint("Approach"));
  EXPECT_EQ(session.approachFootprintTopics().count("Approach"), 0u);
  EXPECT_DOUBLE_EQ(session.geometry().front().x, 1.0);
}

TEST(Session, ApproachPreviewSeparatesSimulatedAndLiveInput)
{
  cm::EditorSession session(nullptr, "preview_sources");
  session.zone = "Approach";
  cm::setParameter(session.draft.parameters(), "Approach.type", YAML::Node("polygon"));
  cm::setParameter(session.draft.parameters(), "Approach.action_type", YAML::Node("approach"));
  cm::setParameter(session.draft.parameters(), "Approach.time_before_collision",
    cm::doubleNode(0.5));
  cm::setParameter(session.draft.parameters(), "Approach.simulation_time_step",
    cm::doubleNode(0.25));
  session.approach_geometry["Approach"] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  session.velocity = {1, 0, 0};
  const auto before = session.draft.serialize();
  EXPECT_TRUE(session.show_approach_preview);
  session.show_approach_preview = false;
  EXPECT_TRUE(session.approachPreview("Approach").empty());
  session.show_approach_preview = true;
  EXPECT_NEAR(session.approachPreview("Approach").back()[0].x, 0.75, 1e-12);
  session.approach_use_live_velocity = true;
  EXPECT_THROW(session.approachPreview("Approach"), std::invalid_argument);
  session.live.input = cm::Velocity{0, 1, 0};
  session.live.input_age = 0.1;
  EXPECT_NEAR(session.approachPreview("Approach").back()[0].y, 0.75, 1e-12);
  session.live.input_age = 2;
  EXPECT_THROW(session.approachPreview("Approach"), std::invalid_argument);
  EXPECT_EQ(session.draft.serialize(), before);
}

TEST(Session, AllApproachPreviewsAreIndependentOfEditorSelection)
{
  cm::EditorSession session(nullptr, "global_approach_previews");
  session.draft = cm::Configuration::parse(
    "monitor:\n  ros__parameters:\n    polygons: [Static, First, Second]\n"
    "    Static: {type: circle, action_type: stop, radius: 0.5}\n"
    "    First: {type: polygon, action_type: approach, time_before_collision: 0.5, "
    "simulation_time_step: 0.25, footprint_topic: /first}\n"
    "    Second: {type: polygon, action_type: approach, time_before_collision: 1.0, "
    "simulation_time_step: 0.25, footprint_topic: /second}\n");
  session.approach_geometry["First"] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  session.approach_geometry["Second"] = {{2, 0}, {3, 0}, {3, 1}, {2, 1}};
  session.velocity = {1, 0, 0};
  for (const std::string selected : {"Static", "First", "Second", ""}) {
    session.zone = selected;
    const auto first = session.approachPreview("First");
    const auto second = session.approachPreview("Second");
    ASSERT_FALSE(first.empty());
    ASSERT_FALSE(second.empty());
    EXPECT_NEAR(first.back()[0].x, 0.75, 1e-12);
    EXPECT_NEAR(second.back()[0].x, 3.25, 1e-12);
    EXPECT_TRUE(session.approachPreview("Static").empty());
    EXPECT_EQ(session.zone, selected);
  }
  session.approach_geometry.erase("First");
  EXPECT_TRUE(session.approachPreview("First").empty());
  EXPECT_FALSE(session.approachPreview("Second").empty());
}

TEST(Session, MonitorStatusShowsOnlyReportedActionAndPolygon)
{
  cm::LiveSnapshot live;
  live.lifecycle = "active";
  live.topics["/scan"] = {"sensor_msgs/msg/LaserScan"};
  auto waiting = cm::monitorStatusText(live, true);
  EXPECT_TRUE(waiting.contains("No report received"));
  EXPECT_FALSE(waiting.contains("sensor_diagnostic"));
  EXPECT_FALSE(waiting.contains("/scan"));
  live.action = "stop";
  live.triggered_polygon = "VelocityZone";
  live.state_age = 120;
  const auto reported = cm::monitorStatusText(live, true);
  EXPECT_TRUE(reported.contains("Last reported action: stop"));
  EXPECT_TRUE(reported.contains("VelocityZone"));
  EXPECT_FALSE(reported.contains("SlowdownZone"));
  EXPECT_FALSE(reported.contains("FootprintApproach"));
  EXPECT_FALSE(reported.contains("sensor_diagnostic"));
  EXPECT_EQ(cm::monitorStatusText(live, false), "Monitor status is off.");
}

TEST(Session, PendingZoneEditsSaveCancelRenameAndKeepOtherEdits)
{
  cm::EditorSession session(nullptr, "zone_transaction");
  session.draft = cm::Configuration::parse(
    "monitor:\n  ros__parameters:\n    polygons: [Zone]\n"
    "    Zone: {type: circle, action_type: stop, radius: 0.5}\n");
  session.zone = "Zone";
  session.beginZoneEdit("Zone");
  session.editZone("Radius", [](YAML::Node node) {
      cm::setParameter(node, "radius", cm::doubleNode(0.7));
  });
  EXPECT_DOUBLE_EQ(cm::numberValue(session.zoneParameters("Zone"), "radius"), 0.7);
  EXPECT_DOUBLE_EQ(cm::numberValue(cm::parameter(session.draft.parameters(), "Zone"), "radius"),
    0.5);
  EXPECT_EQ(session.history.count(), 0);
  session.edit("Unrelated parameter", [](cm::Configuration & c) {
      cm::setParameter(c.parameters(), "base_frame_id", YAML::Node("custom_base"));
  });
  session.cancelZoneEdit();
  EXPECT_DOUBLE_EQ(cm::numberValue(session.zoneParameters("Zone"), "radius"), 0.5);
  EXPECT_EQ(session.baseFrame(), "custom_base");
  session.beginZoneEdit("Zone");
  session.editZone("Radius", [](YAML::Node node) {
      cm::setParameter(node, "radius", cm::doubleNode(0.8));
  });
  session.commitZoneEdit("RenamedZone");
  EXPECT_EQ(session.zone, "RenamedZone");
  EXPECT_EQ(cm::identifiers(session.draft.parameters(), "polygons"),
    std::vector<std::string>{"RenamedZone"});
  EXPECT_DOUBLE_EQ(cm::numberValue(session.zoneParameters("RenamedZone"), "radius"), 0.8);
  EXPECT_EQ(session.history.count(), 2);
  session.history.undo();
  EXPECT_DOUBLE_EQ(cm::numberValue(session.zoneParameters("Zone"), "radius"), 0.5);
  EXPECT_EQ(session.baseFrame(), "custom_base");
}
TEST(Session, PendingVelocityRangeRenameCommitsToSameZone)
{
  cm::EditorSession session(nullptr, "range_transaction");
  session.draft = cm::Configuration::parse(
    "monitor:\n  ros__parameters:\n    polygons: [Zone]\n"
    "    Zone: {type: velocity_polygon, velocity_polygons: [Old], Old: {linear_min: 0.0}}\n");
  session.zone = "Zone";
  session.subpolygon = "Old";
  session.beginZoneEdit("Zone");
  session.commitZoneEdit(session.editingZone(), "Old", "New");
  EXPECT_EQ(session.zone, "Zone");
  EXPECT_EQ(session.subpolygon, "New");
  EXPECT_EQ(cm::identifiers(session.zoneParameters("Zone"), "velocity_polygons"),
    std::vector<std::string>{"New"});
}

TEST(Session, RobotFootprintUsesMonitorNamespaceAndIsIndependentOfZoneSelection)
{
  cm::EditorSession session(nullptr, "footprint_reference");
  session.live.node = "/robot/collision_monitor";
  session.live.topics["/other/local_costmap/published_footprint"] =
  {"geometry_msgs/msg/PolygonStamped"};
  EXPECT_TRUE(session.localFootprintTopic().empty());
  session.live.topics["/robot/local_costmap/published_footprint"] =
  {"geometry_msgs/msg/Polygon"};
  EXPECT_TRUE(session.localFootprintTopic().empty());
  session.live.topics["/robot/local_costmap/published_footprint"] =
  {"geometry_msgs/msg/PolygonStamped"};
  EXPECT_EQ(session.localFootprintTopic(), "/robot/local_costmap/published_footprint");
  session.live.footprint = cm::LivePolygon{{{0, 0}, {1, 0}, {0, 1}}, "odom"};
  ASSERT_TRUE(session.robotFootprint());
  EXPECT_EQ(session.robotFootprint()->frame, "odom");
  session.manual_footprint = cm::readFootprint(YAML::Load("0.3"));
  session.zone = "Approach";
  cm::setParameter(session.draft.parameters(), "Approach.type", YAML::Node("polygon"));
  cm::setParameter(session.draft.parameters(), "Approach.action_type", YAML::Node("approach"));
  EXPECT_EQ(session.robotFootprint()->points.size(), 64u);
  EXPECT_EQ(session.robotFootprint()->frame, session.baseFrame());
  EXPECT_EQ(session.inBaseFrame(*session.robotFootprint()).size(), 64u);
  session.footprint_frame = "custom_base";
  EXPECT_EQ(session.robotFootprint()->frame, "custom_base");
  EXPECT_THROW(session.inBaseFrame(*session.robotFootprint()), std::runtime_error);
}

TEST(Session, OfflineApproachUsesReferenceWithoutChangingTopicsOrLiveGeometry)
{
  cm::EditorSession session(nullptr, "offline_approach");
  session.draft = cm::Configuration::parse(
    "monitor:\n  ros__parameters:\n    base_frame_id: base_link\n"
    "    polygons: [Static, First, Second]\n"
    "    Static: {type: circle, action_type: stop, radius: 0.5}\n"
    "    First: {type: polygon, action_type: approach, footprint_topic: /first, "
    "time_before_collision: 0.5, simulation_time_step: 0.25}\n"
    "    Second: {type: polygon, action_type: approach, footprint_topic: /second, "
    "time_before_collision: 1.0, simulation_time_step: 0.25}\n");
  const auto before = session.draft.serialize();
  session.velocity = {1, 0, 0};
  EXPECT_FALSE(session.usesOfflineApproachFootprint("First"));
  EXPECT_TRUE(session.approachPreview("First").empty());
  session.manual_footprint = {{0.4, 0.3}, {0.4, -0.3}, {-0.4, -0.3}, {-0.4, 0.3}};
  session.footprint_frame = "base_link";
  for (const std::string selected : {"Static", "First", "Second", ""}) {
    session.zone = selected;
    EXPECT_TRUE(session.usesOfflineApproachFootprint("First"));
    EXPECT_TRUE(session.usesOfflineApproachFootprint("Second"));
    EXPECT_FALSE(session.usesOfflineApproachFootprint("Static"));
    const auto first = session.approachPreview("First");
    const auto second = session.approachPreview("Second");
    ASSERT_FALSE(first.empty()); ASSERT_FALSE(second.empty());
    EXPECT_NEAR(first.back().front().x, 1.15, 1e-12);
    EXPECT_NEAR(second.back().front().x, 1.65, 1e-12);
  }
  session.zone = "First";
  EXPECT_EQ(session.geometry().size(), 4u);
  // Received geometry wins even when the monitor itself is not connected.
  session.approach_geometry["First"] = {{1, 0}, {2, 0}, {2, 1}, {1, 1}};
  EXPECT_FALSE(session.usesOfflineApproachFootprint("First"));
  EXPECT_DOUBLE_EQ(session.geometry().front().x, 1);
  // A connected monitor with a missing footprint must remain visibly waiting.
  session.live.connected = true;
  EXPECT_FALSE(session.usesOfflineApproachFootprint("Second"));
  EXPECT_TRUE(session.approachPreview("Second").empty());
  session.live.connected = false;
  session.live.approach_footprints["Second"] = cm::LivePolygon{{}, "missing_tf"};
  EXPECT_FALSE(session.usesOfflineApproachFootprint("Second"));
  EXPECT_TRUE(session.approachPreview("Second").empty());
  session.live.approach_footprints.clear();
  session.footprint_frame = "different_base";
  EXPECT_THROW(session.approachPreview("Second"), std::runtime_error);
  EXPECT_EQ(session.draft.serialize(), before);
  EXPECT_EQ(session.history.count(), 0);
  EXPECT_EQ(session.approachFootprintTopics().at("First"), "/first");
  EXPECT_EQ(session.approachFootprintTopics().at("Second"), "/second");
}
