#include "nav2_collision_monitor_editor/editor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>

#include "QCheckBox"
#include "QColorDialog"
#include "QComboBox"
#include "QDoubleSpinBox"
#include "QFileDialog"
#include "QFormLayout"
#include "QHeaderView"
#include "QLabel"
#include "QLineEdit"
#include "QListWidget"
#include "QMessageBox"
#include "QPlainTextEdit"
#include "QPushButton"
#include "QScrollArea"
#include "QSignalBlocker"
#include "QSplitter"
#include "QTabWidget"
#include "QTimer"
#include "QTreeWidget"
#include "QUuid"
#include "QVBoxLayout"
#include "nav2_collision_monitor_editor/configuration_validator.hpp"
#include "nav2_collision_monitor_editor/editor_session.hpp"
#include "nav2_collision_monitor_editor/editor_widgets.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"
#include "nav2_collision_monitor_editor/yaml_handler.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace nav2_collision_monitor_editor
{
namespace
{
QPushButton * action(
  QBoxLayout *layout, const QString & text, QObject *context,
  std::function<void()> callback)
{
  auto *button = new QPushButton(text);
  layout->addWidget(button);
  QObject::connect(button, &QPushButton::clicked, context, [callback]() {callback();});
  return button;
}
QVBoxLayout * tab(QTabWidget *tabs, const QString & name)
{
  auto *page = new QWidget(tabs);
  auto *layout = new QVBoxLayout(page);
  auto *scroll = new QScrollArea(tabs);
  scroll->setWidgetResizable(true);
  scroll->setWidget(page);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  tabs->addTab(scroll, name);
  return layout;
}
std::string uniqueName(const YAML::Node & p, const std::string & prefix)
{
  for (int i = 1;; ++i) {
    auto name = prefix + std::to_string(i);
    if (!parameter(p, name)) {
      return name;
    }
  }
}
QString velocityText(const std::optional<Velocity> & value, double age)
{
  return value ? QString("(%1, %2, %3), receipt age %4 s")
         .arg(value->x)
         .arg(value->y)
         .arg(value->theta)
         .arg(age, 0, 'f', 2) :
         "Unavailable";
}
}  // namespace
struct EditorPanel::Impl
{
  EditorPanel *panel;
  QPointer<EditorSession> session;
  std::unique_ptr<RosInterface> ros;
  QTimer poll;
  QTabWidget *tabs;
  QComboBox *nodes, *target, *sections, *footprint_topic, *source_topics;
  QLineEdit *session_id, *name;
  QLabel *status, *message;
  QTreeWidget *zones;
  QListWidget *sources, *validation;
  ParameterTable *node_properties, *zone_properties, *source_properties;
  GeometryWidget *geometry;
  VelocityWidget *velocity;
  QPlainTextEdit *live_text, *diff, *raw, *manual_footprint;
  QTableWidget *overrides;
  QCheckBox *snap, *origin;
  QDoubleSpinBox *grid, *opacity;
  std::string source;
  bool refresh_queued{false}, want_draft_read{false};
  std::size_t applied_revision{0};
  QString pending_node, initial_file;

  explicit Impl(EditorPanel *owner)
  : panel(owner), poll(owner)
  {
    session = new EditorSession(owner, QUuid::createUuid().toString(QUuid::WithoutBraces));
    auto *layout = new QVBoxLayout(owner);
    layout->setContentsMargins(4, 4, 4, 4);
    session_id = new QLineEdit(session->id, owner);
    session_id->setReadOnly(true);
    session_id->setToolTip(
        "Use this ID in the Display and Tool Session properties when multiple panels are open.");
    layout->addWidget(new QLabel("Collision Monitor Editor — local draft", owner));
    layout->addWidget(session_id);
    target = new QComboBox(owner);
    target->addItems({"Jazzy", "Lyrical", "Rolling"});
    layout->addWidget(target);
    status = new QLabel("Offline", owner);
    status->setWordWrap(true);
    layout->addWidget(status);
    tabs = new QTabWidget(owner);
    tabs->setUsesScrollButtons(true);
    layout->addWidget(tabs, 1);
    connection();
    zoneTab();
    velocity = new VelocityWidget(session, owner);
    auto *vlayout = tab(tabs, "Velocity Preview");
    vlayout->addWidget(velocity);
    sourceTab();
    liveTab();
    auto *checks = tab(tabs, "Validation");
    action(checks, "Validate draft", owner, [this]() {validateDraft();});
    auto *note = new QLabel(
        "Validation checks configuration consistency. It does not establish robot safety.");
    note->setWordWrap(true);
    checks->addWidget(note);
    validation = new QListWidget(owner);
    validation->setWordWrap(true);
    checks->addWidget(validation);
    QObject::connect(validation, &QListWidget::itemActivated, owner,
      [this](QListWidgetItem *item) {
        navigate(item->data(Qt::UserRole).toString().toStdString());
                     });
    auto *files = new QHBoxLayout;
    layout->addLayout(files);
    action(files, "Import", owner, [this]() {importFile();});
    action(files, "Export", owner, [this]() {exportFile();});
    auto *undo = new QPushButton("Undo", owner);
    files->addWidget(undo);
    auto *redo = new QPushButton("Redo", owner);
    files->addWidget(redo);
    QObject::connect(undo, &QPushButton::clicked, &session->history, &QUndoStack::undo);
    QObject::connect(redo, &QPushButton::clicked, &session->history, &QUndoStack::redo);
    QObject::connect(&session->history, &QUndoStack::canUndoChanged, undo,
                     &QPushButton::setEnabled);
    QObject::connect(&session->history, &QUndoStack::canRedoChanged, redo,
                     &QPushButton::setEnabled);
    undo->setEnabled(false);
    redo->setEnabled(false);
    message = new QLabel(owner);
    message->setWordWrap(true);
    layout->addWidget(message);
    QObject::connect(target, qOverload<int>(&QComboBox::currentIndexChanged), owner,
      [this](int index) {
        session->edit("Change target", [index](Configuration & c) {
          c.target = static_cast<Distribution>(index);
                       });
                     });
    QObject::connect(session, &EditorSession::changed, owner, [this]() {
        if (refresh_queued) {
          return;
        }
        refresh_queued = true;
        QTimer::singleShot(0, panel, [this]() {
          refresh_queued = false;
          refresh();
          Q_EMIT panel->configChanged();
      });
    });
    QObject::connect(&poll, &QTimer::timeout, owner, [this]() {monitor();});
    refresh();
  }
  ~Impl()
  {
    poll.stop();
    ros.reset();
    delete session;
  }
  void guard(const std::function<void()> & call)
  {
    try {
      call();
    } catch (const std::exception & e) {
      message->setText(QString::fromUtf8(e.what()));
    }
  }
  bool confirmReplace(const QString & what)
  {
    return session->history.isClean() ||
           QMessageBox::question(
               panel, "Replace local draft?",
               what + "\nUnsaved draft changes will be replaced. Undo remains available.") ==
           QMessageBox::Yes;
  }
  void connection()
  {
    auto *layout = tab(tabs, "Connection");
    auto *row = new QHBoxLayout;
    layout->addLayout(row);
    nodes = new QComboBox(panel);
    nodes->setEditable(true);
    nodes->setInsertPolicy(QComboBox::NoInsert);
    nodes->setToolTip(
        "Manual fully qualified node name or discovered candidate; node name is not assumed.");
    row->addWidget(nodes, 1);
    action(row, "↻", panel, [this]() {
        if (ros) {
          ros->refresh();
        }
    });
    auto *buttons = new QHBoxLayout;
    layout->addLayout(buttons);
    action(buttons, "Select node", panel, [this]() {
        if (ros) {
          ros->selectNode(nodes->currentText().trimmed().toStdString());
          applied_revision = 0;
        }
    });
    action(buttons, "Offline", panel, [this]() {
        if (ros) {
          ros->selectNode("");
        }
    });
    action(layout, "Read Configuration From Running Node", panel, [this]() {
        if (ros) {
          want_draft_read = true;
          applied_revision = session->live.parameter_revision;
          ros->readConfiguration();
        }
    });
    auto *note = new QLabel(
        "Connected access is read-only. Draft edits never change the monitor. Live topic types "
        "and parameter capabilities come from the selected node.");
    note->setWordWrap(true);
    layout->addWidget(note);
    sections = new QComboBox(panel);
    layout->addWidget(sections);
    QObject::connect(
        sections, qOverload<int>(&QComboBox::currentIndexChanged), panel, [this](int index) {
        if (index < 0 || index >= static_cast<int>(session->draft.sections().size())) {
          return;
        }
        session->edit("Select YAML section",
        [index](Configuration & c) {c.select(c.sections()[index]);});
        });
    node_properties = new ParameterTable(panel);
    layout->addWidget(node_properties);
    node_properties->edited = [this](const std::string & key, const YAML::Node & value) {
        guard([&]() {
            session->edit("Edit node parameter",
            [&](Configuration & c) {setParameter(c.parameters(), key, value);});
      });
      };
    raw = new QPlainTextEdit(panel);
    raw->setPlaceholderText("Selected native ros__parameters YAML, including unknown fields");
    raw->setMinimumHeight(140);
    layout->addWidget(raw);
    action(layout, "Edit selected parameter YAML", panel, [this]() {
        raw->setPlainText(QString::fromStdString(emitYaml(session->draft.parameters())));
    });
    action(layout, "Accept YAML into draft", panel, [this]() {
        guard([&]() {
          auto value = YAML::Load(raw->toPlainText().toStdString());
          if (!value.IsMap()) {
            throw std::runtime_error("Parameters must be a YAML map");
          }
          session->edit("Edit native parameters", [&](Configuration & c) {
            auto p = c.parameters();
            p = YAML::Clone(value);
        });
      });
    });
    layout->addStretch();
  }
  void zoneTab()
  {
    auto *layout = tab(tabs, "Zones");
    zones = new QTreeWidget(panel);
    zones->setHeaderLabels({"Draft zone / velocity range", "Action"});
    zones->setMinimumHeight(140);
    zones->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    zones->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    layout->addWidget(zones);
    QObject::connect(zones, &QTreeWidget::currentItemChanged, panel,
      [this](QTreeWidgetItem *item, QTreeWidgetItem *) {
        if (!item) {
          return;
        }
        session->zone = item->data(0, Qt::UserRole).toString().toStdString();
        session->subpolygon =
        item->data(0, Qt::UserRole + 1).toString().toStdString();
        session->vertex = -1;
        session->notify();
                     });
    QObject::connect(zones, &QTreeWidget::itemChanged, panel, [this](QTreeWidgetItem *item, int) {
        if (item->parent()) {
          return;
        }
        const auto name = item->data(0, Qt::UserRole).toString().toStdString();
        session->edit("Toggle draft zone", [ = ](Configuration & c) {
          setParameter(parameter(c.parameters(), name), "enabled",
                     YAML::Node(item->checkState(0) == Qt::Checked));
      });
    });
    auto *addrow = new QHBoxLayout;
    layout->addLayout(addrow);
    auto *zone_type = new QComboBox(panel);
    zone_type->setObjectName("zoneType");
    zone_type->addItems({"polygon", "circle", "velocity_polygon"});
    addrow->addWidget(zone_type);
    action(addrow, "+ Zone", panel,
      [this, zone_type]() {addZone(zone_type->currentText().toStdString());});
    auto *manage = new QHBoxLayout;
    layout->addLayout(manage);
    action(manage, "+ Range", panel, [this]() {addRange();});
    action(manage, "Duplicate", panel, [this]() {manageSelected("duplicate");});
    action(manage, "Delete", panel, [this]() {manageSelected("delete");});
    action(manage, "↑", panel, [this]() {manageSelected("up");});
    action(manage, "↓", panel, [this]() {manageSelected("down");});
    auto *rename = new QHBoxLayout;
    layout->addLayout(rename);
    name = new QLineEdit(panel);
    rename->addWidget(name);
    action(rename, "Rename", panel, [this]() {manageSelected("rename");});
    auto *details = new QTabWidget(panel);
    layout->addWidget(details);
    auto *properties_layout = tab(details, "Properties");
    auto *geometry_layout = tab(details, "Geometry");
    auto *footprint_layout = tab(details, "Footprint");
    auto *edit = new QComboBox(panel);
    edit->addItems({"Edit / drag vertices", "Create polygon: click, Enter to finish",
        "Move polygon", "Rotate polygon", "Resize circle: click radius"});
    geometry_layout->addWidget(edit);
    QObject::connect(edit, qOverload<int>(&QComboBox::currentIndexChanged), panel,
      [this](int mode) {session->edit_mode = mode;});
    auto *settings = new QHBoxLayout;
    geometry_layout->addLayout(settings);
    snap = new QCheckBox("Snap", panel);
    snap->setChecked(true);
    settings->addWidget(snap);
    grid = new QDoubleSpinBox(panel);
    grid->setDecimals(3);
    grid->setRange(0.001, 10);
    grid->setValue(0.05);
    grid->setSuffix(" m");
    settings->addWidget(grid);
    origin = new QCheckBox("Rotate at origin", panel);
    settings->addWidget(origin);
    QObject::connect(snap, &QCheckBox::toggled, panel, [this](bool on) {
        session->snapping = on;
        Q_EMIT panel->configChanged();
    });
    QObject::connect(grid, qOverload<double>(&QDoubleSpinBox::valueChanged), panel,
      [this](double value) {
        session->grid = value;
        Q_EMIT panel->configChanged();
                     });
    QObject::connect(origin, &QCheckBox::toggled, panel,
      [this](bool value) {session->rotate_origin = value;});
    auto *colors = new QHBoxLayout;
    geometry_layout->addLayout(colors);
    action(colors, "Zone color", panel, [this]() {
        auto color = QColorDialog::getColor(session->zoneColor(session->zone), panel);
        if (color.isValid()) {
          session->colors[session->zone] = color;
          session->notify();
        }
    });
    opacity = new QDoubleSpinBox(panel);
    opacity->setRange(0, 1);
    opacity->setSingleStep(0.05);
    opacity->setValue(0.25);
    colors->addWidget(opacity);
    QObject::connect(opacity, qOverload<double>(&QDoubleSpinBox::valueChanged), panel,
      [this](double value) {
        session->opacity = value;
        session->notify();
                     });
    zone_properties = new ParameterTable(panel);
    properties_layout->addWidget(zone_properties);
    zone_properties->edited = [this](const std::string & key, const YAML::Node & value) {
        guard([&]() {
            session->edit("Edit zone parameter", [&](Configuration & c) {
              auto zone = parameter(c.parameters(), session->zone);
              if (!session->subpolygon.empty()) {
                zone.reset(parameter(zone, session->subpolygon));
              }
              setParameter(zone, key, value);
        });
      });
      };
    geometry = new GeometryWidget(session, panel);
    geometry_layout->addWidget(geometry);
    footprint_topic = new QComboBox(panel);
    footprint_topic->setEditable(true);
    footprint_topic->setToolTip(
        "Any PolygonStamped footprint topic, including local/global costmap published_footprint. "
        "Use an absolute topic for remapped deployments.");
    footprint_layout->addWidget(footprint_topic);
    action(footprint_layout, "Overlay footprint topic", panel, [this]() {
        if (ros) {
          ros->setFootprintTopic(footprint_topic->currentText().trimmed().toStdString());
        }
    });
    manual_footprint = new QPlainTextEdit(panel);
    manual_footprint->setMaximumHeight(70);
    manual_footprint->setPlaceholderText(
        "Manual/YAML footprint: [[x,y], ...] or positive radius");
    footprint_layout->addWidget(manual_footprint);
    action(footprint_layout, "Overlay manual footprint", panel, [this]() {
        guard([&]() {
          auto value = YAML::Load(manual_footprint->toPlainText().toStdString());
          session->manual_footprint =
          value.IsScalar() ? regularPolygon(64, value.as<double>()) : readPoints(value);
          session->notify();
      });
    });
    action(footprint_layout, "Copy footprint into selected geometry", panel,
      [this]() {guard([&]() {copyFootprint();});});
  }
  void sourceTab()
  {
    auto *layout = tab(tabs, "Observation Sources");
    sources = new QListWidget(panel);
    sources->setMinimumHeight(120);
    layout->addWidget(sources);
    QObject::connect(sources, &QListWidget::currentTextChanged, panel,
      [this](const QString & text) {
        source = text.toStdString();
        refresh();
                     });
    auto *add = new QHBoxLayout;
    layout->addLayout(add);
    auto *source_type = new QComboBox(panel);
    source_type->addItems({"scan", "pointcloud", "range", "polygon"});
    add->addWidget(source_type);
    action(add, "+ Source", panel, [this, source_type]() {
        auto type = source_type->currentText().toStdString();
        session->edit("Add observation source", [&](Configuration & c) {
          auto p = c.parameters();
          source = uniqueName(p, "Source");
          auto list = identifiers(p, "observation_sources");
          list.push_back(source);
          setParameter(p, "observation_sources", YAML::Node(list));
          YAML::Node source_node(YAML::NodeType::Map);
          source_node["type"] = type;
          applyDefaults(source_node, sourceFields(c.target, source_node));
          setParameter(p, source, source_node);
      });
    });
    auto *row = new QHBoxLayout;
    layout->addLayout(row);
    action(row, "Delete", panel, [this]() {manageSource("delete");});
    action(row, "↑", panel, [this]() {manageSource("up");});
    action(row, "↓", panel, [this]() {manageSource("down");});
    auto *source_name = new QLineEdit(panel);
    layout->addWidget(source_name);
    source_name->setPlaceholderText("New source name");
    action(layout, "Rename source", panel,
      [this, source_name]() {manageSource(source_name->text().toStdString());});
    source_properties = new ParameterTable(panel);
    layout->addWidget(source_properties);
    source_properties->edited = [this](const std::string & key, const YAML::Node & value) {
        guard([&]() {
            session->edit("Edit observation source", [&](Configuration & c) {
              setParameter(parameter(c.parameters(), source), key, value);
        });
      });
      };
    source_topics = new QComboBox(panel);
    source_topics->setEditable(true);
    layout->addWidget(source_topics);
    action(layout, "Use selected compatible topic", panel, [this]() {
        session->edit("Select source topic", [&](Configuration & c) {
          setParameter(parameter(c.parameters(), source), "topic",
                     YAML::Node(source_topics->currentText().toStdString()));
      });
    });
    layout->addStretch();
  }
  void liveTab()
  {
    auto *layout = tab(tabs, "Live Monitor");
    live_text = new QPlainTextEdit(panel);
    live_text->setReadOnly(true);
    live_text->setMinimumHeight(200);
    layout->addWidget(live_text);
    diff = new QPlainTextEdit(panel);
    diff->setReadOnly(true);
    diff->setPlaceholderText("Live → draft parameter differences");
    layout->addWidget(diff);
    overrides = new QTableWidget(panel);
    overrides->setColumnCount(2);
    overrides->setRowCount(3);
    overrides->setHorizontalHeaderLabels({"Role", "Actual remapped topic"});
    overrides->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    for (int i = 0; i < 3; ++i) {
      overrides->setItem(i, 0, new QTableWidgetItem(QStringList{"input", "output", "state"}[i]));
      overrides->setItem(i, 1, new QTableWidgetItem());
    }
    overrides->setToolTip(
        "Roles: input/output/state, zone:NAME, source:NAME. Empty topic uses loaded parameter. "
        "Read parameters before monitoring.");
    layout->addWidget(overrides);
    action(layout, "+ Topic override", panel, [this]() {
        int row = overrides->rowCount();
        overrides->insertRow(row);
        overrides->setItem(row, 0, new QTableWidgetItem("source:NAME"));
        overrides->setItem(row, 1, new QTableWidgetItem());
    });
    action(layout, "Use monitor topic overrides", panel, [this]() {
        if (!ros) {
          return;
        }
        for (int row = 0; row < overrides->rowCount(); ++row) {
          ros->setTopicOverride(overrides->item(row, 0)->text().toStdString(),
                              overrides->item(row, 1)->text().toStdString());
        }
    });
  }
  void addZone(const std::string & type)
  {
    guard([&]() {
        session->edit("Add zone", [&](Configuration & c) {
          auto p = c.parameters();
          session->zone = uniqueName(p, "Zone");
          session->subpolygon.clear();
          auto names = identifiers(p, "polygons");
          names.push_back(session->zone);
          setParameter(p, "polygons", YAML::Node(names));
          YAML::Node zone(YAML::NodeType::Map);
          zone["type"] = type;
          zone["action_type"] = "stop";
          if (type == "circle") {
            zone["radius"] = doubleNode(0.5);
          } else if (type == "velocity_polygon") {
            zone["velocity_polygons"] = YAML::Load("[]");
          } else {
            zone["points"] = writePoints({{0.5, 0.3}, {0.5, -0.3}, {-0.4, -0.3}, {-0.4, 0.3}});
          }
          applyDefaults(zone, zoneFields(c.target, zone, session->zone));
          setParameter(p, session->zone, zone);
      });
    });
  }
  void addRange()
  {
    if (stringValue(parameter(session->draft.parameters(), session->zone), "type") !=
      "velocity_polygon")
    {
      message->setText("Select a velocity_polygon parent zone first.");
      return;
    }
    session->edit("Add velocity range", [&](Configuration & c) {
        auto zone = parameter(c.parameters(), session->zone);
        auto names = identifiers(zone, "velocity_polygons");
        session->subpolygon = uniqueName(zone, "Range");
        names.push_back(session->subpolygon);
        setParameter(zone, "velocity_polygons", YAML::Node(names));
        YAML::Node range(YAML::NodeType::Map);
        range["points"] = writePoints({{0.5, 0.3}, {0.5, -0.3}, {-0.4, -0.3}, {-0.4, 0.3}});
      // Explicit editor template envelope; upstream requires these values and has no
      // defaults.
        range["linear_min"] = doubleNode(boolValue(zone,
          "holonomic") ? 0.0 : session->envelope.linear_min);
        range["linear_max"] = doubleNode(session->envelope.linear_max);
        range["theta_min"] = doubleNode(session->envelope.theta_min);
        range["theta_max"] = doubleNode(session->envelope.theta_max);
        applyDefaults(range, subPolygonFields(boolValue(zone, "holonomic")));
        setParameter(zone, session->subpolygon, range);
    });
  }
  void manageSelected(const std::string & operation)
  {
    if (session->zone.empty()) {
      return;
    }
    guard([&]() {
        session->edit("Manage zone/range", [&](Configuration & c) {
          const bool sub = !session->subpolygon.empty();
          auto p = sub ? parameter(c.parameters(), session->zone) : c.parameters();
          auto old = sub ? session->subpolygon : session->zone;
          auto key = sub ? "velocity_polygons" : "polygons";
          auto names = identifiers(p, key);
          auto found = std::find(names.begin(), names.end(), old);
          if (found == names.end()) {
            return;
          }
          if (operation == "delete") {
            names.erase(found);
            p.remove(old);
            if (sub) {
              session->subpolygon.clear();
            } else {
              session->zone.clear();
            }
          } else if (operation == "duplicate" || operation == "rename") {
            auto next =
            operation == "duplicate" ? uniqueName(p, old + "Copy") : name->text().toStdString();
            if (!std::regex_match(next, std::regex("[A-Za-z_][A-Za-z0-9_]*")) ||
            parameter(p, next))
            {
              throw std::runtime_error("Choose a unique valid identifier");
            }
            setParameter(p, next, parameter(p, old));
            if (operation == "duplicate") {
              names.insert(found + 1, next);
            } else {
              *found = next;
              p.remove(old);
            }
            if (sub) {
              session->subpolygon = next;
            } else {
              session->zone = next;
            }
          } else {
            auto index = found - names.begin();
            auto next = operation == "up" ? index - 1 : index + 1;
            if (next >= 0 && next < static_cast<decltype(next)>(names.size())) {
              std::swap(names[index], names[next]);
            }
          }
          setParameter(p, key, YAML::Node(names));
      });
    });
  }
  void manageSource(const std::string & operation)
  {
    if (source.empty()) {
      return;
    }
    guard([&]() {
        session->edit("Manage source", [&](Configuration & c) {
          auto p = c.parameters();
          auto names = identifiers(p, "observation_sources");
          auto found = std::find(names.begin(), names.end(), source);
          if (found == names.end()) {
            return;
          }
          if (operation == "delete") {
            p.remove(source);
            names.erase(found);
            source.clear();
          } else if (operation == "up" || operation == "down") {
            auto index = found - names.begin();
            auto next = operation == "up" ? index - 1 : index + 1;
            if (next >= 0 && next < static_cast<decltype(next)>(names.size())) {
              std::swap(names[index], names[next]);
            }
          } else {
            if (!std::regex_match(operation, std::regex("[A-Za-z_][A-Za-z0-9_]*")) ||
            parameter(p, operation))
            {
              throw std::runtime_error("Choose a unique valid source identifier");
            }
            setParameter(p, operation, parameter(p, source));
            p.remove(source);
            *found = operation;
            for (const auto & zone : identifiers(p, "polygons")) {
              auto z = parameter(p, zone);
              auto subset = identifiers(z, "sources_names");
              for (auto & s : subset) {
                if (s == source) {
                  s = operation;
                }
              }
              if (parameter(z, "sources_names")) {
                setParameter(z, "sources_names", YAML::Node(subset));
              }
            }
            source = operation;
          }
          setParameter(p, "observation_sources", YAML::Node(names));
      });
    });
  }
  void refresh()
  {
    guard([&]() {
        QSignalBlocker bt(target), bs(sections), bz(zones), bo(sources);
        target->setCurrentIndex(static_cast<int>(session->draft.target));
        sections->clear();
        for (const auto & path : session->draft.sections()) {
          QStringList parts;
          for (const auto & key : path) {
            parts << QString::fromStdString(key);
          }
          sections->addItem(parts.join("/"));
          if (path == session->draft.selected()) {
            sections->setCurrentIndex(sections->count() - 1);
          }
        }
        zones->clear();
        const auto p = session->draft.parameters();
        auto zone_names = identifiers(p, "polygons");
        if (std::find(zone_names.begin(), zone_names.end(), session->zone) == zone_names.end()) {
          session->zone = zone_names.empty() ? "" : zone_names.front();
          session->subpolygon.clear();
        }
        auto source_names = identifiers(p, "observation_sources");
        if (std::find(source_names.begin(), source_names.end(), source) == source_names.end()) {
          source = source_names.empty() ? "" : source_names.front();
        }

        for (const auto & name : identifiers(p, "polygons")) {
          const auto z = parameter(p, name);
          auto *item =
          new QTreeWidgetItem(zones, {QString::fromStdString(name),
            QString::fromStdString(stringValue(z, "action_type"))});
          item->setData(0, Qt::UserRole, QString::fromStdString(name));
          item->setCheckState(0, boolValue(z, "enabled", true) ? Qt::Checked : Qt::Unchecked);
          for (const auto & sub : identifiers(z, "velocity_polygons")) {
            auto *child = new QTreeWidgetItem(item, {QString::fromStdString(sub)});
            child->setData(0, Qt::UserRole, QString::fromStdString(name));
            child->setData(0, Qt::UserRole + 1, QString::fromStdString(sub));
            if (session->zone == name && session->subpolygon == sub) {
              zones->setCurrentItem(child);
            }
          }
          if (session->zone == name && session->subpolygon.empty()) {
            zones->setCurrentItem(item);
          }
          item->setExpanded(true);
        }
        name->setText(QString::fromStdString(session->subpolygon.empty() ? session->zone :
                                                                         session->subpolygon));
        node_properties->populate(p, nodeFields(session->draft.target));
        auto z = parameter(p, session->zone);
        zone_properties->populate(
          session->subpolygon.empty() ? z : parameter(z, session->subpolygon),
          session->subpolygon.empty() ? zoneFields(session->draft.target, z, session->zone) :
                                        subPolygonFields(boolValue(z, "holonomic")));
        zone_properties->setEnabled(!session->zone.empty());
        geometry->refresh();
        velocity->refresh();
        sources->clear();
        for (const auto & s : identifiers(p, "observation_sources")) {
          sources->addItem(QString::fromStdString(s));
          if (s == source) {
            sources->setCurrentRow(sources->count() - 1);
          }
        }
        auto s = parameter(p, source);
        source_properties->populate(s, sourceFields(session->draft.target, s));
        source_properties->setEnabled(!source.empty());
        refreshTopics();
        validateDraft();
    });
  }
  void validateDraft()
  {
    guard([&]() {
        validation->clear();
        auto results = validate(session->draft, session->envelope);
        auto connected = validateConnected(session->draft, session->live);
        results.insert(results.end(), connected.begin(), connected.end());
        node_properties->showIssues(results, "");
        zone_properties->showIssues(
          results,
          session->zone + "." + (session->subpolygon.empty() ? "" : session->subpolygon + "."));
        source_properties->showIssues(results, source + ".");
        for (const auto & r : results) {
          const auto severity = r.severity == Severity::Error ? "ERROR" :
          r.severity == Severity::Warning ? "WARNING" :
          "INFO";
          auto *item = new QListWidgetItem(
            QString::fromStdString(std::string(severity) + " " + r.path + ": " + r.explanation),
            validation);
          item->setData(Qt::UserRole, QString::fromStdString(r.path));
          item->setToolTip(QString::fromStdString(r.suggestion));
        }
        if (results.empty()) {
          validation->addItem(
            "No configuration issues found. Robot safety is not established by this check.");
        }
    });
  }
  void navigate(const std::string & path)
  {
    auto first = path.substr(0, path.find('.'));
    auto zones = identifiers(session->draft.parameters(), "polygons");
    if (std::find(zones.begin(), zones.end(), first) != zones.end()) {
      session->zone = first;
      session->subpolygon.clear();
      auto remainder = path.substr(std::min(path.size(), first.size() + 1));
      auto sub = remainder.substr(0, remainder.find('.'));
      auto ranges =
        identifiers(parameter(session->draft.parameters(), first), "velocity_polygons");
      if (std::find(ranges.begin(), ranges.end(), sub) != ranges.end()) {
        session->subpolygon = sub;
      }
      tabs->setCurrentIndex(1);
      refresh();
      zone_properties->focusPath(
          session->subpolygon.empty() ?
                remainder :
                remainder.substr(std::min(remainder.size(), sub.size() + 1)));
    } else {
      auto list = identifiers(session->draft.parameters(), "observation_sources");
      if (std::find(list.begin(), list.end(), first) != list.end()) {
        source = first;
        tabs->setCurrentIndex(3);
        refresh();
        source_properties->focusPath(path.substr(path.find('.') + 1));
      } else {
        tabs->setCurrentIndex(0);
        node_properties->focusPath(path);
      }
    }
  }
  void importFile()
  {
    auto filename = QFileDialog::getOpenFileName(panel, "Import native ROS parameter YAML", {},
                                                 "YAML (*.yaml *.yml);;All files (*)");
    if (filename.isEmpty()) {
      return;
    }
    guard([&]() {
        auto next = loadYaml(filename.toStdString());
        next.target = session->draft.target;
        if (!confirmReplace("Import " + filename + "?")) {
          return;
        }
        session->edit("Import YAML", [&](Configuration & c) {c = next;});
        session->history.setClean();
        message->setText(
          "Imported. YAML comments/formatting/anchors are not preserved; values and "
          "unrelated sections are retained.");
    });
  }
  void exportFile()
  {
    guard([&]() {
        auto results = validate(session->draft, session->envelope);
        if (hasErrors(results)) {
          tabs->setCurrentIndex(5);
          message->setText("Resolve validation errors before exporting.");
          return;
        }
        auto filename = QFileDialog::getSaveFileName(panel, "Export native ROS parameter YAML", {},
                                                   "YAML (*.yaml)");
        if (filename.isEmpty()) {
          return;
        }
        bool overwrite = std::filesystem::exists(filename.toStdString());
        if (overwrite && QMessageBox::question(panel, "Replace existing file?",
                                             "Replace " + filename + "?") != QMessageBox::Yes)
        {
          return;
        }
        auto answer =
        QMessageBox::question(panel, "Export scope",
                                "Export the complete updated parameter file?\nChoose No to "
                                "export only the selected node, retaining its namespace.",
                                QMessageBox::Yes | QMessageBox::No | QMessageBox::Cancel);
        if (answer == QMessageBox::Cancel) {
          return;
        }
        saveYaml(session->draft, filename.toStdString(), answer == QMessageBox::No, overwrite);
        session->history.setClean();
        message->setText("Exported native YAML. Deploy through your normal launch workflow.");
    });
  }
  void refreshTopics()
  {
    const auto current = source_topics->currentText();
    const auto fp = footprint_topic->currentText();
    QSignalBlocker sb(source_topics), fb(footprint_topic);
    source_topics->clear();
    footprint_topic->clear();
    auto type = sourceMessageType(
        stringValue(parameter(session->draft.parameters(), source), "type", "scan"));
    for (const auto & topic : session->live.topics) {
      if (std::find(topic.second.begin(), topic.second.end(), type) != topic.second.end()) {
        source_topics->addItem(QString::fromStdString(topic.first));
      }
      if (std::find(topic.second.begin(), topic.second.end(),
                    "geometry_msgs/msg/PolygonStamped") != topic.second.end())
      {
        footprint_topic->addItem(QString::fromStdString(topic.first));
      }
    }
    source_topics->setEditText(current);
    footprint_topic->setEditText(fp);
  }
  void monitor()
  {
    if (!ros || !session) {
      return;
    }
    guard([&]() {
        session->live = ros->snapshot();
        auto & live = session->live;
        status->setText(QString::fromStdString(live.status + "\nNode: " + live.node +
                                             " | Lifecycle: " + live.lifecycle));
        auto selected = nodes->currentText();
        QSignalBlocker block(nodes);
        nodes->clear();
        for (const auto & candidate : live.candidates) {
          nodes->addItem(QString::fromStdString(candidate));
        }
        nodes->setEditText(selected);
        if (want_draft_read && live.parameter_revision > applied_revision &&
        live.parameters.IsMap())
        {
          want_draft_read = false;
          applied_revision = live.parameter_revision;
          if (confirmReplace("Replace draft with the parameter snapshot from " +
                           QString::fromStdString(live.node) + "?"))
          {
            YAML::Node document;
            document[live.node]["ros__parameters"] = YAML::Clone(live.parameters);
            auto next = Configuration::parse(emitYaml(document));
            next.target = session->draft.target;
            session->edit("Read node configuration", [&](Configuration & c) {c = next;});
          }
        }
        QString text = "ACTUAL MONITORED STATE (passive)\n";
        text += QString::fromStdString("Node: " + live.node + "\nLifecycle: " + live.lifecycle +
                                     "\nAction: " + live.action +
                                     "\nTriggered polygon: " + live.triggered_polygon);
        text += QString(
                  "\nState receipt age: %1 s (state message has no stamp)\nInput [%2]: "
                  "%3\nOutput [%4]: %5")
        .arg(live.state_age, 0, 'f', 2)
        .arg(QString::fromStdString(live.input_type))
        .arg(velocityText(live.input, live.input_age))
        .arg(QString::fromStdString(live.output_type))
        .arg(velocityText(live.output, live.output_age));
        if (live.input && live.output) {
          const double delta =
          std::hypot(live.input->x - live.output->x, live.input->y - live.output->y) +
          std::abs(live.input->theta - live.output->theta);
          text += delta > 1e-6 ? "\nLatest samples differ (not time-synchronized)." :
          "\nLatest velocity samples agree.";
        }
        for (auto & entry : live.sources) {
          auto & s = entry.second;
          Ogre::Vector3 p, b;
          Ogre::Quaternion q, bq;
          s.tf_available =
          panel->getDisplayContext() && !s.frame.empty() &&
          panel->getDisplayContext()->getFrameManager()->getTransform(s.frame, p, q) &&
          panel->getDisplayContext()->getFrameManager()->getTransform(session->baseFrame(), b,
                                                                        bq);
          text += QString(
                    "\n\n%1: %2\n%3 | publishers %4 | %5 Hz\nReceipt age %6 s | stamp age at "
                    "receipt %7 s\nFrame %8 | latest TF %9 | timeout %10\n%11")
          .arg(QString::fromStdString(entry.first))
          .arg(QString::fromStdString(s.topic))
          .arg(QString::fromStdString(s.type))
          .arg(s.publishers)
          .arg(s.hz, 0, 'f', 2)
          .arg(s.age, 0, 'f', 2)
          .arg(s.stamp_age, 0, 'f', 2)
          .arg(QString::fromStdString(s.frame))
          .arg(s.tf_available ? "available" : "missing")
          .arg(s.timed_out ? "expired/unreceived" : "within configured limit")
          .arg(QString::fromStdString(s.qos));
        }
        if (live.parameters.IsMap()) {
          bool consecutive = false, exclusions = false;
          for (const auto & name : identifiers(live.parameters, "polygons")) {
            consecutive |=
            static_cast<bool>(parameter(live.parameters, name + ".trigger_consecutive_points"));
          }
          for (const auto & name : identifiers(live.parameters, "observation_sources")) {
            exclusions |= static_cast<bool>(parameter(live.parameters, name + ".exclusion_zones"));
          }
          text += "\n\nDetected node parameter capabilities: ";
          text +=
          consecutive ? "consecutive thresholds declared; " : "consecutive thresholds absent; ";
          text += exclusions ? "source exclusions declared" : "source exclusions absent";
          text += "\nBuild ROS: " + QString::fromUtf8(qgetenv("ROS_DISTRO")) +
          " | Target: " + QString::fromStdString(distributionName(session->draft.target));
        }
        text +=
        "\n\nSource timing and latest TF are independent editor diagnostics; no claim of "
        "internal Collision Monitor processing equivalence.";
        live_text->setPlainText(text);
        QStringList differences;
        if (live.parameters.IsMap()) {
          for (const auto & line : parameterDiff(live.parameters, session->draft.parameters())) {
            differences << QString::fromStdString(line);
          }
        }
        diff->setPlainText(differences.join('\n'));
        refreshTopics();
        validateDraft();
    });
  }
  void copyFootprint()
  {
    Polygon points = session->manual_footprint;
    if (session->live.footprint) {
      auto *context = panel->getDisplayContext();
      Ogre::Vector3 base, footprint;
      Ogre::Quaternion bq, fq;
      if (!context ||
        !context->getFrameManager()->getTransform(session->baseFrame(),
                                                    session->live.footprint->stamp, base, bq) ||
        !context->getFrameManager()->getTransform(session->live.footprint->frame, footprint,
                                                    fq))
      {
        throw std::runtime_error(
            "Cannot copy footprint: missing transform into editor base frame");
      }
      points.clear();
      for (auto point : session->live.footprint->points) {
        const auto p =
          bq.Inverse() * (footprint + fq * Ogre::Vector3(point.x, point.y, point.z) - base);
        points.push_back({p.x, p.y});
      }
    }
    if (points.empty()) {
      throw std::runtime_error("No footprint available; overlay a topic or manual polygon first");
    }
    if (stringValue(parameter(session->draft.parameters(), session->zone), "type") == "circle") {
      throw std::runtime_error(
          "Select a polygon/range to copy footprint vertices; use enclosing circle operation for "
          "circles");
    }
    session->setGeometry(points);
  }
};
EditorPanel::EditorPanel(QWidget *parent)
: rviz_common::Panel(parent), impl_(std::make_unique<Impl>(this)) {}
EditorPanel::~EditorPanel() = default;
void EditorPanel::onInitialize()
{
  auto *existing = findSession(getDisplayContext(), impl_->session->id);
  if (existing && existing != impl_->session) {
    impl_->session->id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    impl_->session_id->setText(impl_->session->id);
  }
  impl_->session->setParent(getDisplayContext());
  if (auto node = getDisplayContext()->getRosNodeAbstraction().lock()) {
    impl_->ros = std::make_unique<RosInterface>(node->get_raw_node());
    if (!impl_->pending_node.isEmpty()) {
      impl_->ros->selectNode(impl_->pending_node.toStdString());
    }
    impl_->ros->setFootprintTopic(impl_->footprint_topic->currentText().toStdString());
    for (int row = 0; row < impl_->overrides->rowCount(); ++row) {
      impl_->ros->setTopicOverride(impl_->overrides->item(row, 0)->text().toStdString(),
                                   impl_->overrides->item(row, 1)->text().toStdString());
    }
    impl_->poll.start(500);
  }
}
void EditorPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  auto & i = *impl_;
  config.mapSetValue("Session", i.session->id);
  config.mapSetValue("Node", i.nodes->currentText());
  config.mapSetValue("Target", static_cast<int>(i.session->draft.target));
  config.mapSetValue("Draft", QString::fromStdString(i.session->draft.serialize()));
  config.mapSetValue("SelectedSection",
      QString::fromStdString(emitYaml(YAML::Node(i.session->draft.selected()))));
  config.mapSetValue("Snap", i.session->snapping);
  config.mapSetValue("Grid", i.session->grid);
  config.mapSetValue("Opacity", i.session->opacity);
  config.mapSetValue("RotateOrigin", i.session->rotate_origin);
  config.mapSetValue("FootprintTopic", i.footprint_topic->currentText());
  config.mapSetValue("ManualFootprint", i.manual_footprint->toPlainText());
  auto colors = config.mapMakeChild("Colors");
  for (const auto & color : i.session->colors) {
    colors.mapSetValue(QString::fromStdString(color.first), color.second.name());
  }
  auto remaps = config.mapMakeChild("TopicOverrides");
  for (int row = 0; row < i.overrides->rowCount(); ++row) {
    remaps.mapSetValue(i.overrides->item(row, 0)->text(), i.overrides->item(row, 1)->text());
  }
}
void EditorPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  auto & i = *impl_;
  i.guard([&]() {
      QString value;
      int target = 0;
      if (config.mapGetString("Session", &value)) {
      // Duplicated RViz panel configs receive a fresh ID; do not steal another panel's state.
        auto *existing = findSession(getDisplayContext(), value);
        if (!existing || existing == i.session) {
          i.session->id = value;
          i.session_id->setText(value);
        }
      }
      if (config.mapGetString("Draft", &value)) {
        i.session->draft = Configuration::parse(value.toStdString());
      }
      if (config.mapGetString("SelectedSection", &value)) {
        i.session->draft.select(YAML::Load(value.toStdString()).as<KeyPath>());
      }
      if (config.mapGetInt("Target", &target) && target >= 0 && target < 3) {
        i.session->draft.target = static_cast<Distribution>(target);
      }
      if (config.mapGetString("Node", &value)) {
        i.pending_node = value;
        i.nodes->setEditText(value);
        if (i.ros) {
          i.ros->selectNode(value.toStdString());
        }
      }
      bool on;
      float number;
      if (config.mapGetBool("Snap", &on)) {
        i.snap->setChecked(on);
      }
      if (config.mapGetFloat("Grid", &number)) {
        i.grid->setValue(number);
      }
      if (config.mapGetFloat("Opacity", &number)) {
        i.opacity->setValue(number);
      }
      if (config.mapGetBool("RotateOrigin", &on)) {
        i.origin->setChecked(on);
      }
      if (config.mapGetString("FootprintTopic", &value)) {
        i.footprint_topic->setEditText(value);
        if (i.ros) {
          i.ros->setFootprintTopic(value.toStdString());
        }
      }
      if (config.mapGetString("ManualFootprint", &value)) {
        i.manual_footprint->setPlainText(value);
      }
      auto colors = config.mapGetChild("Colors");
      for (auto iter = colors.mapIterator(); iter.isValid(); iter.advance()) {
        QString color;
        if (iter.currentChild().getValue().isValid()) {
          color = iter.currentChild().getValue().toString();
          i.session->colors[iter.currentKey().toStdString()] = QColor(color);
        }
      }
      auto remaps = config.mapGetChild("TopicOverrides");
      if (remaps.isValid()) {i.overrides->setRowCount(0);}
      for (auto iter = remaps.mapIterator(); iter.isValid(); iter.advance()) {
        auto role = iter.currentKey();
        auto topic = iter.currentChild().getValue().toString();
        int row = i.overrides->rowCount();
        i.overrides->insertRow(row);
        i.overrides->setItem(row, 0, new QTableWidgetItem(role));
        i.overrides->setItem(row, 1, new QTableWidgetItem(topic));
        if (i.ros) {
          i.ros->setTopicOverride(role.toStdString(), topic.toStdString());
        }
      }
      i.session->history.clear();
      i.session->notify();
  });
}
}  // namespace nav2_collision_monitor_editor
PLUGINLIB_EXPORT_CLASS(nav2_collision_monitor_editor::EditorPanel, rviz_common::Panel)
