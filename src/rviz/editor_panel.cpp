#include "nav2_collision_monitor_editor/editor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <regex>
#include <sstream>

#include "QCheckBox"
#include "QColorDialog"
#include "QComboBox"
#include "QDoubleSpinBox"
#include "QDialog"
#include "QDialogButtonBox"
#include "QMenu"
#include "QToolButton"
#include "QFileDialog"
#include "QFormLayout"
#include "QHeaderView"
#include "QInputDialog"
#include "QLabel"
#include "QLineEdit"
#include "QAbstractItemView"
#include "QListWidget"
#include "QMessageBox"
#include "QPlainTextEdit"
#include "QPushButton"
#include "QScrollArea"
#include "QScreen"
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
void fitInitialEditorSize(QDialog *dialog)
{
  const auto available = dialog->screen() ?
    dialog->screen()->availableGeometry().size() : QSize(1280, 800);
  const auto limit = (available - QSize(40, 60)).expandedTo(QSize(240, 240));
  const auto metrics = dialog->fontMetrics();
  const QSize preferred(std::max(800, metrics.horizontalAdvance('M') * 72),
    std::max(600, metrics.height() * 24));
  dialog->setMinimumSize(QSize(640, 480).boundedTo(limit));
  dialog->resize(preferred.boundedTo(limit));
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
  QComboBox *nodes, *sections, *footprint_topic;
  QLineEdit *session_id, *name, *source_name, *footprint_frame;
  QLabel *status, *message, *configuration_status, *footprint_status;
  QDialog *zone_dialog, *node_dialog, *source_dialog, *live_dialog;
  QPlainTextEdit *connection_details;
  QTreeWidget *zones, *configuration_tree;
  QListWidget *sources, *validation;
  ParameterTable *node_properties, *zone_properties, *source_properties;
  GeometryWidget *geometry;
  FootprintPreview *footprint_preview;
  VelocityWidget *velocity;
  QPlainTextEdit *live_text, *live_details, *diff, *raw, *manual_footprint;
  QTableWidget *overrides;
  QCheckBox *snap, *origin, *live_enabled, *show_information, *auto_footprint, *show_footprint;
  QLabel *validation_summary, *source_error, *zone_error;
  std::vector<ValidationResult> validation_results;
  QDoubleSpinBox *grid, *opacity;
  std::string source, editing_source_name, editing_zone_range;
  YAML::Node source_working, source_original;
  KeyPath source_edit_section;
  bool source_editing{false}, adding_source{false}, source_dialog_sized{false},
  zone_dialog_sized{false};
  bool refresh_queued{false}, want_draft_read{false}, find_node{true};
  bool preview_refresh_queued{false};
  std::size_t applied_revision{0};
  QString pending_node{"/collision_monitor"}, overlay_footprint_topic;
  std::string ui_configuration, ui_zone, ui_subpolygon;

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
    configuration_status = new QLabel(owner);
    configuration_status->setObjectName("configurationOrigin");
    configuration_status->setWordWrap(true);
    layout->addWidget(configuration_status);
    status = new QLabel("Offline", owner);
    status->setWordWrap(true);
    layout->addWidget(status);
    tabs = new QTabWidget(owner);
    tabs->setUsesScrollButtons(true);
    layout->addWidget(tabs, 1);
    connection();
    zoneTab();
    velocity = new VelocityWidget(session, owner);
    auto *vlayout = tab(tabs, "Velocity");
    vlayout->addWidget(velocity);
    sourceTab();
    footprintTab();
    liveTab();
    QObject::connect(tabs, &QTabWidget::currentChanged, owner, [this](int index) {
        if (index == 2) {
          velocity->refresh();
        }
    });
    auto *checks = tab(tabs, "Checks");
    action(checks, "Validate draft", owner, [this]() {validateDraft();});
    auto *note = new QLabel(
        "Validation checks configuration consistency. It does not establish robot safety.");
    note->setWordWrap(true);
    checks->addWidget(note);
    validation_summary = new QLabel(owner);
    checks->addWidget(validation_summary);
    show_information = new QCheckBox("Show informational messages", owner);
    checks->addWidget(show_information);
    QObject::connect(show_information, &QCheckBox::toggled, owner,
      [this](bool) {renderValidation();});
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
    QObject::connect(session, &EditorSession::changed, owner, [this]() {
        if (refresh_queued) {
          return;
        }
        refresh_queued = true;
        QTimer::singleShot(0, panel, [this]() {
          refresh_queued = false;
          const auto configuration = session->draft.serialize();
          if (configuration != ui_configuration || session->zone != ui_zone ||
          session->subpolygon != ui_subpolygon)
          {
            refresh();
          } else {
            updateOrigin();
            if (tabs->currentIndex() == 2) {
              velocity->refresh();
            }
          }
          Q_EMIT panel->configChanged();
      });
    });
    QObject::connect(session, &EditorSession::previewChanged, owner, [this]() {
        if (!geometry->isVisible() || preview_refresh_queued) {
          return;
        }
        preview_refresh_queued = true;
        QTimer::singleShot(100, panel, [this]() {
          preview_refresh_queued = false;
          if (geometry->isVisible()) {
            geometry->refresh();
          }
        });
    });
    QObject::connect(session, &EditorSession::zoneEditChanged, owner, [this]() {
        QTimer::singleShot(0, panel, [this]() {
          if (!session->editingZone().empty()) {refresh();}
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
  void updateOrigin()
  {
    const auto origin = session->geometryOrigin();
    const QString text = origin == "LOADED" ? "Loaded from node · unchanged" :
      origin == "LOCAL" ? "Local configuration" : "Modified locally · not applied";
    configuration_status->setText(text);
    configuration_status->setToolTip(QString::fromStdString(session->configurationStatus()));
  }
  void openZoneEditor()
  {
    if (session->zone.empty()) {
      return;
    }
    if (session->editingZone().empty()) {
      session->beginZoneEdit(session->zone);
      editing_zone_range = session->subpolygon;
      name->setText(QString::fromStdString(editing_zone_range.empty() ? session->zone :
          editing_zone_range));
      zone_error->clear();
    } else {
      session->zone = session->editingZone();
      session->subpolygon = editing_zone_range;
    }
    refresh();
    if (!zone_dialog_sized) {
      fitInitialEditorSize(zone_dialog);
      zone_dialog_sized = true;
    }
    zone_dialog->show();
    zone_dialog->raise();
    zone_dialog->activateWindow();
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
    nodes->setObjectName("monitorNode");
    nodes->setEditable(true);
    nodes->setEditText(pending_node);
    nodes->setCompleter(nullptr);
    QObject::connect(nodes->lineEdit(), &QLineEdit::textEdited, panel,
      [this](const QString &) {find_node = false;});
    nodes->setInsertPolicy(QComboBox::NoInsert);
    nodes->setToolTip(
        "Refresh finds collision_monitor in any namespace and probes custom names by parameters. "
        "Type a fully qualified name to select a node manually.");
    row->addWidget(nodes, 1);
    action(row, "↻", panel, [this]() {
        find_node = true;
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
    connection_details = new QPlainTextEdit(panel);
    connection_details->setReadOnly(true);
    connection_details->setObjectName("connectionDetails");
    connection_details->setMaximumHeight(120);
    connection_details->hide();
    auto *details_button = new QPushButton("Connection details…", panel);
    layout->addWidget(details_button);
    layout->addWidget(connection_details);
    QObject::connect(details_button, &QPushButton::clicked, panel, [this]() {
        connection_details->setVisible(connection_details->isHidden());
    });
    node_dialog = new QDialog(panel);
    node_dialog->setObjectName("nodeSettingsDialog");
    node_dialog->setWindowTitle("Node settings · local configuration");
    node_dialog->resize(640, 560);
    auto *node_layout = new QVBoxLayout(node_dialog);
    auto *preferences = new QFormLayout;
    preferences->addRow("Editor session ID", session_id);
    node_layout->addLayout(preferences);
    action(layout, "Node settings…", panel, [this]() {
        node_dialog->show();
        node_dialog->raise();
    });
    auto *connection_layout = layout;
    auto *settings_tabs = new QTabWidget(node_dialog);
    node_layout->addWidget(settings_tabs, 1);
    layout = tab(settings_tabs, "Parameters");
    configuration_tree = new QTreeWidget(node_dialog);
    configuration_tree->setObjectName("configurationTree");
    configuration_tree->setToolTip("Double-click a zone, source, or parameter to edit it.");
    configuration_tree->setHeaderLabels({"Configuration", "Value / type"});
    configuration_tree->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    configuration_tree->header()->setSectionResizeMode(1, QHeaderView::Stretch);
    auto *tree_layout = tab(settings_tabs, "Zones and sources");
    tree_layout->addWidget(configuration_tree);
    QObject::connect(configuration_tree, &QTreeWidget::itemDoubleClicked, panel,
      [this](QTreeWidgetItem *item, int) {
        const auto path = item->data(0, Qt::UserRole).toString();
        if (!path.isEmpty()) {
          node_dialog->hide();
          navigate(path.toStdString());
        }
      });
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
    layout = tab(settings_tabs, "Advanced YAML");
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
    auto *close = new QDialogButtonBox(QDialogButtonBox::Close, node_dialog);
    node_layout->addWidget(close);
    QObject::connect(close, &QDialogButtonBox::rejected, node_dialog, &QDialog::hide);
    connection_layout->addStretch();
  }
  void zoneTab()
  {
    auto *layout = tab(tabs, "Zones");
    zones = new QTreeWidget(panel);
    zones->setHeaderLabels({"Configured zone / velocity range", "Action"});
    zones->setMinimumHeight(180);
    zones->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    zones->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    layout->addWidget(zones, 1);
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
      [this, zone_type]() {
        addZone(zone_type->currentText().toStdString());
        })->setObjectName("addZoneButton");
    auto *manage = new QHBoxLayout;
    layout->addLayout(manage);
    auto *edit_button = action(manage, "Edit…", panel, [this]() {openZoneEditor();});
    edit_button->setObjectName("editZoneButton");
    QObject::connect(zones, &QTreeWidget::itemDoubleClicked, panel,
      [this](QTreeWidgetItem *, int) {openZoneEditor();});
    auto *more = new QToolButton(panel);
    more->setText("More");
    more->setObjectName("zoneMoreActions");
    more->setPopupMode(QToolButton::InstantPopup);
    auto *menu = new QMenu(more);
    auto add_command = [&](const QString & label, const std::string & operation) {
        auto *command = menu->addAction(label);
        QObject::connect(command, &QAction::triggered, panel,
          [this, operation]() {manageSelected(operation);});
      };
    auto *range = menu->addAction("Add velocity range");
    QObject::connect(range, &QAction::triggered, panel, [this]() {addRange();});
    add_command("Duplicate", "duplicate");
    add_command("Delete", "delete");
    menu->addSeparator();
    add_command("Move up", "up");
    add_command("Move down", "down");
    more->setMenu(menu);
    manage->addWidget(more);
    zone_dialog = new QDialog(panel);
    zone_dialog->setObjectName("zoneEditorDialog");
    zone_dialog->setSizeGripEnabled(true);
    auto *editor_layout = new QVBoxLayout(zone_dialog);
    auto *hint =
      new QLabel("Save changes keeps the zone configuration; Cancel discards pending edits.",
        zone_dialog);
    hint->setWordWrap(true);
    editor_layout->addWidget(hint);
    auto *rename = new QHBoxLayout;
    editor_layout->addLayout(rename);
    rename->addWidget(new QLabel("Name", zone_dialog));
    name = new QLineEdit(panel);
    name->setObjectName("zoneName");
    rename->addWidget(name);
    auto *details = new QTabWidget(zone_dialog);
    editor_layout->addWidget(details, 1);
    auto *properties_layout = tab(details, "Properties");
    auto *geometry_layout = tab(details, "Geometry");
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
    zone_properties->options = [this](const Field & field) {
        return field.key == "sources_names" ? identifiers(session->draft.parameters(),
          "observation_sources") : std::vector<std::string>{};
      };
    zone_properties->edited = [this](const std::string & key, const YAML::Node & value) {
        guard([&]() {
            session->editZone("Edit zone parameter", [&](YAML::Node zone) {
              if (!session->subpolygon.empty()) {
                zone.reset(parameter(zone, session->subpolygon));
              }
              setParameter(zone, key, value);
        });
      });
      };
    geometry = new GeometryWidget(session, panel);
    geometry_layout->addWidget(geometry);
    zone_error = new QLabel(zone_dialog);
    zone_error->setWordWrap(true);
    zone_error->setTextFormat(Qt::PlainText);
    editor_layout->addWidget(zone_error);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Save | QDialogButtonBox::Cancel,
        zone_dialog);
    buttons->setObjectName("zoneEditorButtons");
    buttons->button(QDialogButtonBox::Save)->setText("Save changes");
    editor_layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, panel, [this]() {
        try {
          const auto next_name = name->text().trimmed().toStdString();
          if (!std::regex_match(next_name, std::regex("[A-Za-z_][A-Za-z0-9_]*"))) {
            throw std::invalid_argument("Choose a valid zone or velocity-range name");
          }
          session->commitZoneEdit(editing_zone_range.empty() ? next_name : session->editingZone(),
            editing_zone_range, editing_zone_range.empty() ? "" : next_name);
          zone_dialog->accept();
          refresh();
        } catch (const std::exception & error) {
          zone_error->setText(QString::fromUtf8(error.what()));
        }
    });
    QObject::connect(buttons, &QDialogButtonBox::rejected, zone_dialog, &QDialog::reject);
    QObject::connect(zone_dialog, &QDialog::rejected, panel, [this]() {
        session->cancelZoneEdit();
        refresh();
    });
  }
  void sourceTab()
  {
    auto *layout = tab(tabs, "Sources");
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
    action(add, "+ Source", panel, [this]() {openSourceEditor(true);});
    auto *row = new QHBoxLayout;
    layout->addLayout(row);
    action(row, "Delete", panel, [this]() {manageSource("delete");});
    action(row, "↑", panel, [this]() {manageSource("up");});
    action(row, "↓", panel, [this]() {manageSource("down");});
    auto *edit_source = action(row, "Edit…", panel, [this]() {openSourceEditor();});
    edit_source->setObjectName("editSourceButton");
    QObject::connect(sources, &QListWidget::itemDoubleClicked, panel,
      [this](QListWidgetItem *) {openSourceEditor();});
    source_dialog = new QDialog(panel);
    source_dialog->setObjectName("sourceEditorDialog");
    source_dialog->setSizeGripEnabled(true);
    auto *source_layout = new QVBoxLayout(source_dialog);
    layout = source_layout;
    auto *hint =
      new QLabel("Save changes updates the local configuration. Cancel discards this edit.",
      source_dialog);
    hint->setWordWrap(true);
    layout->addWidget(hint);
    source_name = new QLineEdit(panel);
    auto *name_form = new QFormLayout;
    name_form->addRow("Name", source_name);
    layout->addLayout(name_form);
    source_name->setObjectName("sourceRename");
    source_name->setPlaceholderText("Enter a source name…");
    auto placeholder_palette = source_name->palette();
    auto placeholder_color = placeholder_palette.color(QPalette::Text);
    placeholder_color.setAlpha(110);
    placeholder_palette.setColor(QPalette::PlaceholderText, placeholder_color);
    source_name->setPalette(placeholder_palette);
    source_properties = new ParameterTable(panel);
    layout->addWidget(source_properties);
    source_properties->options = [this](const Field & field) {
        std::vector<std::string> topics;
        if (field.key != "topic") {return topics;}
        const auto type = sourceMessageType(stringValue(
          source_working, "type", "scan"));
        for (const auto & topic : session->live.topics) {
          if (std::find(topic.second.begin(), topic.second.end(), type) != topic.second.end()) {
            topics.push_back(topic.first);
          }
        }
        return topics;
      };
    source_properties->edited = [this](const std::string & key, const YAML::Node & value) {
        if (!source_editing) {return;}
        setParameter(source_working, key, value);
        if (key == "type") {
          applyDefaults(source_working, sourceFields(session->draft.target, source_working));
          QTimer::singleShot(0, panel, [this]() {
              if (source_editing) {refreshSourceEditor();}
          });
        }
      };
    action(layout, "Refresh available topics", panel, [this]() {if (ros) {ros->refresh();}});
    source_error = new QLabel(source_dialog);
    source_error->setObjectName("sourceEditorError");
    source_error->setWordWrap(true);
    source_error->setTextFormat(Qt::PlainText);
    layout->addWidget(source_error);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Save | QDialogButtonBox::Cancel,
      source_dialog);
    buttons->setObjectName("sourceEditorButtons");
    buttons->button(QDialogButtonBox::Save)->setText("Save changes");
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, panel, [this]() {saveSourceEditor();});
    QObject::connect(buttons, &QDialogButtonBox::rejected, source_dialog, &QDialog::reject);
    QObject::connect(source_dialog, &QDialog::rejected, panel, [this]() {
        source_editing = false;
        source_working.reset(YAML::Node(YAML::NodeType::Undefined));
    });
  }
  void refreshSourceEditor()
  {
    if (!source_editing) {return;}
    source_properties->populate(source_working,
        sourceFields(session->draft.target, source_working));
    source_properties->setEnabled(true);
    source_dialog->setWindowTitle(adding_source ? "Add observation source" :
      "Edit observation source · " + QString::fromStdString(editing_source_name));
  }
  void openSourceEditor(bool create = false)
  {
    if (!source_editing) {
      if (!create && source.empty()) {return;}
      adding_source = create;
      source_error->clear();
      source_edit_section = session->draft.selected();
      editing_source_name = create ? uniqueName(session->draft.parameters(), "Source") : source;
      if (create) {
        source_working.reset(YAML::Node(YAML::NodeType::Map));
        source_working["type"] = "scan";
        applyDefaults(source_working, sourceFields(session->draft.target, source_working));
      } else {
        source_working.reset(YAML::Clone(parameter(session->draft.parameters(), source)));
      }
      source_original.reset(YAML::Clone(source_working));
      source_name->setText(QString::fromStdString(editing_source_name));
      source_editing = true;
      refreshSourceEditor();
    }
    if (!source_dialog_sized) {
      fitInitialEditorSize(source_dialog);
      source_dialog_sized = true;
    }
    source_dialog->show();
    source_dialog->raise();
    source_dialog->activateWindow();
  }
  void saveSourceEditor()
  {
    try {
      if (!source_editing) {return;}
      const auto next_name = source_name->text().trimmed().toStdString();
      if (!std::regex_match(next_name, std::regex("[A-Za-z_][A-Za-z0-9_]*"))) {
        throw std::runtime_error("Choose a valid observation source name");
      }
      if (session->draft.selected() != source_edit_section) {
        throw std::runtime_error(
            "The selected configuration changed. Cancel and reopen this editor.");
      }
      session->edit(adding_source ? "Add observation source" : "Edit observation source",
        [&](Configuration & c) {
          auto p = c.parameters();
          auto names = identifiers(p, "observation_sources");
          if ((adding_source || next_name != editing_source_name) && parameter(p, next_name)) {
            throw std::runtime_error("That name is already in use");
          }
          if (adding_source) {
            names.push_back(next_name);
          } else {
            auto found = std::find(names.begin(), names.end(), editing_source_name);
            if (found == names.end() ||
            emitYaml(parameter(p, editing_source_name)) != emitYaml(source_original))
            {
              throw std::runtime_error(
                "This source changed while the editor was open. Cancel and reopen it.");
            }
            *found = next_name;
            if (next_name != editing_source_name) {
              p.remove(editing_source_name);
              for (const auto & zone : identifiers(p, "polygons")) {
                auto z = parameter(p, zone);
                if (!parameter(z, "sources_names")) {continue;}
                auto subset = identifiers(z, "sources_names");
                std::replace(subset.begin(), subset.end(), editing_source_name, next_name);
                setParameter(z, "sources_names", YAML::Node(subset));
              }
            }
          }
          setParameter(p, next_name, source_working);
          setParameter(p, "observation_sources", YAML::Node(names));
          });
      source = next_name;
      source_editing = false;
      source_dialog->accept();
      refresh();
    } catch (const std::exception & error) {
      source_error->setText(QString::fromUtf8(error.what()));
    }
  }
  void liveTab()
  {
    auto *layout = tab(tabs, "Live");
    live_enabled = new QCheckBox("Monitor reported status", panel);
    live_enabled->setToolTip(
        "Optional monitoring. Leave off for lightweight configuration editing.");
    layout->addWidget(live_enabled);
    QObject::connect(live_enabled, &QCheckBox::toggled, panel, [this](bool enabled) {
        if (ros) {
          ros->setMonitoringEnabled(enabled);
        }
    });

    live_text = new QPlainTextEdit(panel);
    live_text->setReadOnly(true);
    live_text->setObjectName("monitorStatus");
    live_text->setMinimumHeight(140);
    live_text->setMaximumHeight(240);
    layout->addWidget(live_text);
    auto *explanation = new QLabel(
      "The monitor reports one selected action and polygon, not every matching zone.", panel);
    explanation->setWordWrap(true);
    layout->addWidget(explanation);
    live_dialog = new QDialog(panel);
    live_dialog->setWindowTitle("Monitor details");
    live_dialog->resize(640, 480);
    auto *dialog_layout = new QVBoxLayout(live_dialog);
    auto *details_tabs = new QTabWidget(live_dialog);
    dialog_layout->addWidget(details_tabs);
    auto *main_layout = layout;
    action(main_layout, "Monitor details…", panel, [this]() {
        live_dialog->show(); live_dialog->raise();
    });
    main_layout->addStretch();
    layout = tab(details_tabs, "Velocities and topics");
    live_details = new QPlainTextEdit(live_dialog);
    live_details->setReadOnly(true);
    layout->addWidget(live_details);
    layout = tab(details_tabs, "Configuration differences");
    diff = new QPlainTextEdit(panel);
    diff->setReadOnly(true);
    diff->setPlaceholderText("Live → draft parameter differences");
    layout->addWidget(diff);
    layout = tab(details_tabs, "Topic overrides");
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
        "Roles: input/output/state, zone:NAME. Empty topic uses loaded parameter. "
        "Read parameters before monitoring.");
    layout->addWidget(overrides);
    action(layout, "+ Topic override", panel, [this]() {
        int row = overrides->rowCount();
        overrides->insertRow(row);
        overrides->setItem(row, 0, new QTableWidgetItem("zone:NAME"));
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
    auto *close = new QDialogButtonBox(QDialogButtonBox::Close, live_dialog);
    dialog_layout->addWidget(close);
    QObject::connect(close, &QDialogButtonBox::rejected, live_dialog, &QDialog::hide);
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
    if (stringValue(session->zoneParameters(session->zone), "type") !=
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
  void footprintTab()
  {
    auto *layout = tab(tabs, "Footprint");
    show_footprint = new QCheckBox("Show robot footprint in RViz", panel);
    show_footprint->setObjectName("showRobotFootprint");
    show_footprint->setChecked(true);
    layout->addWidget(show_footprint);
    QObject::connect(show_footprint, &QCheckBox::toggled, panel, [this](bool on) {
        session->show_footprint = on;
        session->notify();
      });
    footprint_preview = new FootprintPreview(session, panel);
    layout->addWidget(footprint_preview);
    footprint_status = new QLabel(panel);
    footprint_status->setWordWrap(true);
    layout->addWidget(footprint_status);
    auto_footprint = new QCheckBox("Automatically use local costmap footprint", panel);
    auto_footprint->setObjectName("automaticFootprint");
    auto_footprint->setChecked(true);
    layout->addWidget(auto_footprint);
    footprint_topic = new QComboBox(panel);
    footprint_topic->setEditable(true);
    footprint_topic->setObjectName("footprintTopic");
    footprint_topic->setToolTip("Select a PolygonStamped topic or type a remapped topic name.");
    footprint_topic->setEnabled(false);
    layout->addWidget(footprint_topic);
    QObject::connect(auto_footprint, &QCheckBox::toggled, panel, [this](bool on) {
        footprint_topic->setEnabled(!on);
        if (on) {session->manual_footprint.clear();}
        syncFootprint();
        session->notify();
      });
    action(layout, "Use footprint topic", panel, [this]() {
        auto_footprint->setChecked(false);
        overlay_footprint_topic = footprint_topic->currentText().trimmed();
        session->manual_footprint.clear();
        session->live.footprint.reset();
        syncFootprint();
        session->notify();
      });
    manual_footprint = new QPlainTextEdit(panel);
    manual_footprint->setObjectName("manualFootprint");
    manual_footprint->setMaximumHeight(70);
    manual_footprint->setPlaceholderText("[[x,y], ...] or radius in metres");
    layout->addWidget(manual_footprint);
    footprint_frame = new QLineEdit(panel);
    footprint_frame->setObjectName("footprintFrame");
    footprint_frame->setPlaceholderText("Footprint frame (empty = editor base frame)");
    layout->addWidget(footprint_frame);
    action(layout, "Use manual footprint", panel, [this]() {
        guard([&]() {
          useManualFootprint(readFootprint(YAML::Load(
            manual_footprint->toPlainText().toStdString())));
        });
      })->setObjectName("useManualFootprint");
    action(layout, "Load footprint from YAML…", panel, [this]() {
        const auto filename = QFileDialog::getOpenFileName(panel, "Load costmap footprint", {},
            "YAML (*.yaml *.yml);;All files (*)");
        if (!filename.isEmpty()) {
          guard([&]() {loadConfiguredFootprint(loadYaml(filename.toStdString()), true);});
        }
      });
    action(layout, "Copy footprint into selected geometry", panel,
      [this]() {guard([&]() {copyFootprint();});});
    auto *hint = new QLabel("Reference overlay only. YAML/manual footprints use the configured "
        "shape before costmap padding. Approach zones keep their own footprint_topic setting.");
    hint->setWordWrap(true);
    layout->addWidget(hint);
    layout->addStretch();
  }
  void useManualFootprint(const Polygon & points)
  {
    auto_footprint->setChecked(false);
    session->manual_footprint = points;
    session->footprint_frame = footprint_frame->text().trimmed().toStdString();
    session->live.footprint.reset();
    overlay_footprint_topic.clear();
    syncFootprint();
    footprint_preview->update();
    session->notify();
  }
  void loadConfiguredFootprint(Configuration config, bool choose)
  {
    QStringList names;
    std::vector<KeyPath> candidates;
    int local = -1;
    for (const auto & section : config.sections()) {
      config.select(section);
      if (!parameter(config.parameters(), "footprint") &&
        !parameter(config.parameters(), "robot_radius")) {continue;}
      names << QString::fromStdString(config.sectionName());
      candidates.push_back(section);
      if (names.back().contains("/local_costmap/")) {
        local = local == -1 ? static_cast<int>(candidates.size()) - 1 : -2;
      }
    }
    if (candidates.empty()) {
      if (choose) {throw std::runtime_error("No footprint or robot_radius in this parameter file");}
      return;
    }
    int index = local >= 0 ? local : 0;
    if (candidates.size() > 1) {
      if (!choose && local < 0) {return;}
      if (choose) {
        bool ok;
        const auto name = QInputDialog::getItem(panel, "Load footprint",
            "Costmap parameter section",
            names, index, false, &ok);
        if (!ok) {return;}
        index = names.indexOf(name);
      }
    }
    config.select(candidates[index]);
    const auto points = readFootprint(config.parameters());
    manual_footprint->setPlainText(formatParameterValue(writePoints(points), "points"));
    footprint_frame->setText(QString::fromStdString(stringValue(config.parameters(),
        "robot_base_frame")));
    useManualFootprint(points);
  }
  void syncFootprint()
  {
    if (auto_footprint->isChecked()) {
      const auto topic = QString::fromStdString(session->localFootprintTopic());
      if (topic != overlay_footprint_topic) {session->live.footprint.reset();}
      overlay_footprint_topic = topic;
      QSignalBlocker block(footprint_topic);
      footprint_topic->setEditText(topic);
    }
    if (ros) {ros->setFootprintTopic(overlay_footprint_topic.toStdString());}
    if (!session->manual_footprint.empty()) {
      footprint_status->setText("Manual / YAML footprint · " +
        QString::fromStdString(session->robotFootprint()->frame));
    } else if (session->live.footprint) {
      footprint_status->setText(overlay_footprint_topic + " · " +
        QString::fromStdString(session->live.footprint->frame));
    } else {
      footprint_status->setText(overlay_footprint_topic.isEmpty() ?
        "No local costmap footprint found. Choose a topic or load a footprint from YAML." :
        "Waiting for PolygonStamped on " + overlay_footprint_topic);
    }
  }
  void syncApproachTopics()
  {
    const auto topics = session->approachFootprintTopics();
    if (ros) {
      ros->setApproachFootprintTopics(topics);
    }
  }
  void updateApproachGeometry()
  {
    session->approach_geometry.clear();
    session->approach_status.clear();
    for (const auto & entry : session->approachFootprintTopics()) {
      auto & text = session->approach_status[entry.first];
      const auto received = session->live.approach_footprints.find(entry.first);
      if (received == session->live.approach_footprints.end()) {
        text = "Waiting for PolygonStamped on " +
          RosInterface::resolveTopic(session->live.node, entry.second);
        continue;
      }
      const auto & footprint = received->second;
      try {
        session->approach_geometry[entry.first] = session->inBaseFrame(footprint);
        text = "Topic-driven approach footprint (read-only)";
      } catch (const std::exception & e) {
        text = e.what();
      }
    }
    if (session->usesApproachFootprint(session->zone) && geometry->isVisible()) {
      geometry->refresh();
    }
  }
  void refresh()
  {
    guard([&]() {
        QSignalBlocker bs(sections), bz(zones), bo(sources);
        updateOrigin();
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
        const bool editing_zone = !session->editingZone().empty();
        zones->setEnabled(!editing_zone);
        panel->findChild<QComboBox *>("zoneType")->setEnabled(!editing_zone);
        panel->findChild<QPushButton *>("addZoneButton")->setEnabled(!editing_zone);
        panel->findChild<QToolButton *>("zoneMoreActions")->setEnabled(!editing_zone);
        if (!editing_zone) {
          name->setText(QString::fromStdString(session->subpolygon.empty() ? session->zone :
            session->subpolygon));
        }
        zone_dialog->setWindowTitle("Edit zone · " + QString::fromStdString(session->zone) +
        (session->subpolygon.empty() ? "" : "/" + QString::fromStdString(session->subpolygon)));
        auto fields = nodeFields(session->draft.target);
        fields.erase(std::remove_if(fields.begin(), fields.end(), [](const Field & field) {
          return field.key == "polygons" || field.key == "observation_sources";
          }), fields.end());
        node_properties->populate(p, fields);
        configuration_tree->clear();
        for (const auto & category : {"polygons", "observation_sources"}) {
          auto *root = new QTreeWidgetItem(configuration_tree,
          {QString(category) == "polygons" ? "Zones" : "Observation sources"});
          for (const auto & entry : identifiers(p, category)) {
            const auto node = parameter(p, entry);
            auto *child = new QTreeWidgetItem(root, {QString::fromStdString(entry),
              QString::fromStdString(stringValue(node, "type"))});
            child->setData(0, Qt::UserRole, QString::fromStdString(entry));
            std::function<void(QTreeWidgetItem *, const YAML::Node &, const std::string &)> append;
            append = [&](QTreeWidgetItem *parent, const YAML::Node & values,
            const std::string & path) {
              if (!values.IsMap()) {return;}
              for (const auto & value : values) {
                const auto key = value.first.as<std::string>();
                auto *property = new QTreeWidgetItem(parent, {QString::fromStdString(key),
                  formatParameterValue(value.second, key)});
                property->setData(0, Qt::UserRole, QString::fromStdString(path + "." + key));
                property->setToolTip(1, QString::fromStdString(emitYaml(value.second)));
                append(property, value.second, path + "." + key);
              }
            };
            append(child, node, entry);
          }
          root->setExpanded(true);
        }
        auto z = session->zoneParameters(session->zone);
        zone_properties->populate(
          session->subpolygon.empty() ? z : parameter(z, session->subpolygon),
          session->subpolygon.empty() ? zoneFields(session->draft.target, z, session->zone) :
                                        subPolygonFields(boolValue(z, "holonomic")));
        zone_properties->setEnabled(!session->zone.empty());
        syncApproachTopics();
        geometry->refresh();
        if (tabs->currentIndex() == 2) {
          velocity->refresh();
        }
        sources->clear();
        for (const auto & s : identifiers(p, "observation_sources")) {
          sources->addItem(QString::fromStdString(s));
          if (s == source) {
            sources->setCurrentRow(sources->count() - 1);
          }
        }
        if (source_editing && !source_dialog->isVisible()) {refreshSourceEditor();}
        footprint_preview->update();
        refreshTopics();
        ui_configuration = session->draft.serialize();
        ui_zone = session->zone;
        ui_subpolygon = session->subpolygon;
        validation->clear();
        validation_results.clear();
        validation_summary->setText("Not checked since the last change");
        validation->addItem("Configuration changed. Click Validate draft to check it.");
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
        validation_results = std::move(results);
        renderValidation();
    });
  }
  void renderValidation()
  {
    if (!validation) {return;}
    validation->clear();
    std::stable_sort(validation_results.begin(), validation_results.end(),
      [](const ValidationResult & a, const ValidationResult & b) {return a.severity < b.severity;});
    std::size_t errors = 0, warnings = 0, information = 0;
    for (const auto & issue : validation_results) {
      if (issue.severity == Severity::Error) {
        ++errors;
      } else if (issue.severity == Severity::Warning) {++warnings;} else {++information;}
      if (issue.severity == Severity::Information && !show_information->isChecked()) {continue;}
      const auto severity = issue.severity == Severity::Error ? "ERROR" :
        issue.severity == Severity::Warning ? "WARNING" : "INFO";
      auto *item = new QListWidgetItem(QString::fromStdString(
        std::string(severity) + " " + issue.path + ": " + issue.explanation), validation);
      item->setData(Qt::UserRole, QString::fromStdString(issue.path));
      item->setToolTip(QString::fromStdString(issue.suggestion));
    }
    validation_summary->setText(QString("%1 errors · %2 warnings · %3 informational")
      .arg(errors).arg(warnings).arg(information));
    if (errors == 0 && warnings == 0) {
      validation->addItem("No errors or warnings. Informational messages are optional.");
    }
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
      openZoneEditor();
      zone_properties->focusPath(
          session->subpolygon.empty() ?
                remainder :
                remainder.substr(std::min(remainder.size(), sub.size() + 1)));
    } else {
      auto list = identifiers(session->draft.parameters(), "observation_sources");
      if (std::find(list.begin(), list.end(), first) != list.end()) {
        source = first;
        tabs->setCurrentIndex(3);
        openSourceEditor();
        source_properties->focusPath(path.substr(path.find('.') + 1));
      } else {
        tabs->setCurrentIndex(0);
        node_dialog->show();
        node_dialog->raise();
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
        session->clearNodeOrigin();
        session->rememberExportBaseline();
        session->history.setClean();
        message->setText(
          "Imported. YAML comments/formatting/anchors are not preserved; values and "
          "unrelated sections are retained.");
        loadConfiguredFootprint(next, false);
    });
  }
  void exportFile()
  {
    guard([&]() {
        auto results = validate(session->draft, session->envelope);
        if (hasErrors(results)) {
          const auto count = std::count_if(results.begin(), results.end(),
          [](const ValidationResult & issue) {return issue.severity == Severity::Error;});
          if (QMessageBox::warning(panel, "Export configuration with errors?",
            QString("Validation found %1 error(s). Save this unfinished configuration anyway?\n"
              "It may not be usable by Nav2. Review the Checks tab before deploying.").arg(count),
            QMessageBox::Save | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Save)
          {
            return;
          }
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
        QDialog options_dialog(panel);
        options_dialog.setWindowTitle("Export options");
        options_dialog.setObjectName("exportOptions");
        auto *layout = new QVBoxLayout(&options_dialog);
        auto *scope = new QComboBox(&options_dialog);
        scope->setObjectName("exportScope");
        scope->addItems({"Full selected node configuration", "Changes only since last import/read",
          "Complete imported parameter file"});
        layout->addWidget(scope);
        const bool different = session->draft.serialize() != session->draft.serialize(true);
        if (!different) {
          scope->setItemData(2, 0, Qt::UserRole - 1);
          auto *note =
          new QLabel("Only this node is loaded; complete-file export adds no other nodes.");
          note->setWordWrap(true);
          layout->addWidget(note);
        }
        auto *compact = new QCheckBox("Include explicit values that equal Nav2 defaults",
          &options_dialog);
        compact->setChecked(true);
        layout->addWidget(compact);
        auto *qos = new QCheckBox("Include ROS qos_overrides settings", &options_dialog);
        qos->setChecked(true);
        layout->addWidget(qos);
        QObject::connect(scope, qOverload<int>(&QComboBox::currentIndexChanged),
          &options_dialog, [compact](int index) {compact->setEnabled(index != 1);});
        auto *numbers = new QCheckBox("Clean known numeric values (12 significant digits)",
          &options_dialog);
        numbers->setChecked(true);
        layout->addWidget(numbers);
        auto *note = new QLabel("Unknown parameters and unrelated nodes are preserved. "
          "Turn off numeric cleaning for exact stored precision.");
        note->setWordWrap(true);
        layout->addWidget(note);
        auto *buttons = new QDialogButtonBox(QDialogButtonBox::Save | QDialogButtonBox::Cancel);
        layout->addWidget(buttons);
        QObject::connect(buttons, &QDialogButtonBox::accepted, &options_dialog, &QDialog::accept);
        QObject::connect(buttons, &QDialogButtonBox::rejected, &options_dialog, &QDialog::reject);
        if (options_dialog.exec() != QDialog::Accepted) {return;}
        const ExportOptions export_options{!compact->isChecked(), numbers->isChecked(),
          qos->isChecked()};
        if (scope->currentIndex() == 1) {
          std::vector<std::string> removed;
          auto changes = changesOnlyExport(session->draft, session->exportBaseline(),
            export_options, &removed);
          if (changes.parameters().size() == 0) {
            QMessageBox::information(panel, "No parameter changes to export",
              removed.empty() ? "No changes since the last import/read." :
              "Only parameter removals remain. Export the full node configuration instead.");
            return;
          }
          if (!removed.empty()) {
            QString paths;
            for (const auto & path : removed) {paths += "\n" + QString::fromStdString(path);}
            if (QMessageBox::warning(panel, "Removed parameters",
                "A YAML overlay cannot delete parameters from an earlier file. "
                "These removals will not be represented:" + paths,
                QMessageBox::Save | QMessageBox::Cancel) != QMessageBox::Save) {return;}
          }
          saveYaml(changes, filename.toStdString(), true, overwrite);
        } else {
          saveYaml(session->draft, filename.toStdString(), scope->currentIndex() == 0,
            overwrite, export_options);
        }
        session->history.setClean();
        message->setText("Exported native YAML. Deploy through your normal launch workflow.");
    });
  }
  void refreshTopics()
  {
    if (auto *combo = source_properties->findChild<QComboBox *>("parameterTopic")) {
      if (!combo->lineEdit()->hasFocus() && !combo->view()->isVisible()) {
        const auto current = combo->currentText();
        const auto topics = source_properties->options(Field{"topic", ParameterType::String,
              YAML::Node(), "", false});
        QStringList previous, available;
        for (int i = 0; i < combo->count(); ++i) {previous << combo->itemText(i);}
        for (const auto & topic : topics) {available << QString::fromStdString(topic);}
        if (previous != available) {
          QSignalBlocker block(combo);
          combo->clear(); combo->addItems(available); combo->setEditText(current);
        }
      }
    }
    if (footprint_topic->lineEdit()->hasFocus() || footprint_topic->view()->isVisible()) {return;}
    const auto current = footprint_topic->currentText();
    QSignalBlocker block(footprint_topic);
    footprint_topic->clear();
    for (const auto & topic : session->live.topics) {
      if (std::find(topic.second.begin(), topic.second.end(),
          "geometry_msgs/msg/PolygonStamped") != topic.second.end())
      {footprint_topic->addItem(QString::fromStdString(topic.first));}
    }
    footprint_topic->setEditText(current);
  }
  void monitor()
  {
    if (!ros || !session) {
      return;
    }
    guard([&]() {
        session->live = ros->snapshot();
        auto & live = session->live;
        const auto details = QString::fromStdString(live.status + "\nNode: " + live.node +
          " | Lifecycle: " + live.lifecycle);
        status->setText(live.node.empty() ? "Offline" :
          QString::fromStdString(live.node + (live.connected ? " · " + live.lifecycle :
        " · disconnected")));
        status->setToolTip(details);
        if (connection_details->isVisible()) {
          updateReadOnlyText(connection_details, details);
        }
        // Never rebuild an editable combo while the user is typing or choosing an item.
        if (!nodes->lineEdit()->hasFocus() && !nodes->view()->isVisible()) {
          QStringList candidates;
          QStringList conventional;
          for (const auto & candidate : live.candidates) {
            auto value = QString::fromStdString(candidate);
            candidates.push_back(value);
            if (value.section('/', -1) == "collision_monitor") {
              conventional.push_back(value);
            }
          }
          candidates.sort();
          auto selected = nodes->currentText();
          if (find_node) {
            if (conventional.size() == 1) {
              selected = conventional.front();
              find_node = false;
            } else if (conventional.isEmpty() && candidates.size() == 1) {
              selected = candidates.front();
              find_node = false;
            }
          }
          QStringList previous;
          for (int i = 0; i < nodes->count(); ++i) {
            previous.push_back(nodes->itemText(i));
          }
          if (previous != candidates || selected != nodes->currentText()) {
            QSignalBlocker block(nodes);
            nodes->clear();
            nodes->addItems(candidates);
            nodes->setEditText(selected);
          }
        }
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
            session->loadNodeConfiguration(next, live.node);
            source.clear();
            tabs->setCurrentIndex(1);
            message->setText("Loaded node configuration.");
          }
        }
        syncApproachTopics();
        updateApproachGeometry();
        syncFootprint();
        if (footprint_preview->isVisible()) {
          refreshTopics();
          footprint_preview->update();
        }
        if (source_dialog->isVisible()) {refreshTopics();}
        if (tabs->currentIndex() != 5 && !live_dialog->isVisible()) {
          return;
        }
        updateReadOnlyText(live_text, monitorStatusText(live, live_enabled->isChecked()));
        if (!live_dialog->isVisible()) {return;}
        QString text = "MONITOR REPORT (passive; state is transition-based)\n";
        text += QString::fromStdString("Node: " + live.node + "\nLifecycle: " + live.lifecycle +
          "\nLast reported action: " + (live.state_age <
        0 ? "Waiting for a state message" : live.action) +
          "\nLast reported polygon: " + (live.state_age < 0 ? "Not reported" :
        live.triggered_polygon.empty() ? "None" : live.triggered_polygon));
        text += QString("\nState topic: %1 | publishers %2\n%3")
        .arg(QString::fromStdString(live.state_topic.empty() ? "Not configured" : live.state_topic))
        .arg(live.state_publishers)
        .arg(live.state_age < 0 ? "No state received; this topic is not a heartbeat." :
          QString("Last state received %1 s ago (message has no stamp)").arg(live.state_age, 0, 'f',
          2));
        text += QString("\n\nInput topic: %1 | publishers %2\n[%3]: %4"
          "\nOutput topic: %5 | publishers %6\n[%7]: %8")
        .arg(QString::fromStdString(live.input_topic)).arg(live.input_publishers)
        .arg(QString::fromStdString(live.input_type.empty() ? "Type not discovered" :
          live.input_type))
        .arg(velocityText(live.input, live.input_age))
        .arg(QString::fromStdString(live.output_topic)).arg(live.output_publishers)
        .arg(QString::fromStdString(live.output_type.empty() ? "Type not discovered" :
          live.output_type))
        .arg(velocityText(live.output, live.output_age));
        if (live.input_publishers == 0) {
          text +=
          "\nNo publisher on monitor input: no new command-driven collision processing expected.";
        }
        if (live.output_mixed_types) {
          text +=
          "\nOutput topic advertises mixed message types; using this monitor's publisher type.";
        }
        if (live.input && live.output) {
          const double delta =
          std::hypot(live.input->x - live.output->x, live.input->y - live.output->y) +
          std::abs(live.input->theta - live.output->theta);
          text += delta > 1e-6 ? "\nLatest samples differ (not time-synchronized)." :
          "\nLatest velocity samples agree.";
        }
        if (!live_enabled->isChecked()) {
          text = "Live monitoring is off.\nEnable subscriptions above to receive monitor state "
          "and velocity samples. Configuration reading does not require live monitoring.";
        }
        updateReadOnlyText(live_details, text);
        QStringList differences;
        if (live.parameters.IsMap()) {
          for (const auto & line : parameterDiff(live.parameters, session->draft.parameters())) {
            differences << QString::fromStdString(line);
          }
        }
        updateReadOnlyText(diff, differences.join('\n'));
    });
  }
  void copyFootprint()
  {
    if (session->zone.empty() || session->usesApproachFootprint(session->zone)) {
      throw std::runtime_error("Select a static polygon or velocity range to copy the footprint");
    }
    const auto footprint = session->robotFootprint();
    if (!footprint || footprint->points.empty()) {
      throw std::runtime_error("Load a robot footprint or select its topic first");
    }
    const auto points = session->inBaseFrame(*footprint);
    if (stringValue(session->zoneParameters(session->zone), "type") == "circle") {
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
    impl_->ros->setMonitoringEnabled(impl_->live_enabled->isChecked());
    if (!impl_->pending_node.isEmpty()) {
      impl_->ros->selectNode(impl_->pending_node.toStdString());
    }
    impl_->syncFootprint();
    impl_->syncApproachTopics();
    for (int row = 0; row < impl_->overrides->rowCount(); ++row) {
      impl_->ros->setTopicOverride(impl_->overrides->item(row, 0)->text().toStdString(),
                                   impl_->overrides->item(row, 1)->text().toStdString());
    }
    impl_->poll.start(1000);
  }
}
void EditorPanel::save(rviz_common::Config config) const
{
  // Replace old panel payloads too, so re-saving an old RViz file removes embedded drafts.
  config.setType(rviz_common::Config::Empty);
  rviz_common::Panel::save(config);
  auto & i = *impl_;
  config.mapSetValue("Session", i.session->id);
  config.mapSetValue("Node", i.nodes->currentText());
  config.mapSetValue("Snap", i.session->snapping);
  config.mapSetValue("Grid", i.session->grid);
  config.mapSetValue("Opacity", i.session->opacity);
  config.mapSetValue("RotateOrigin", i.session->rotate_origin);
  config.mapSetValue("ApproachPreview", i.session->show_approach_preview);
  config.mapSetValue("ApproachLiveVelocity", i.session->approach_use_live_velocity);
  config.mapSetValue("AutomaticFootprint", i.auto_footprint->isChecked());
  config.mapSetValue("ShowFootprint", i.session->show_footprint);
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
      if (config.mapGetString("Session", &value)) {
      // Duplicated RViz panel configs receive a fresh ID; do not steal another panel's state.
        auto *existing = findSession(getDisplayContext(), value);
        if (!existing || existing == i.session) {
          i.session->id = value;
          i.session_id->setText(value);
        }
      }
      // A loaded RViz layout always starts a fresh editor, including legacy files with drafts.
      i.zone_dialog->hide();
      i.source_dialog->hide();
      i.source_editing = false;
      i.source_working.reset(YAML::Node(YAML::NodeType::Undefined));
      i.source.clear();
      i.want_draft_read = false;
      i.session->cancelZoneEdit();
      Configuration empty;
      empty.target = i.session->draft.target;
      i.session->draft = empty;
      i.session->clearNodeOrigin();
      i.session->rememberExportBaseline();
      i.session->zone.clear();
      i.session->subpolygon.clear();
      i.session->vertex = -1;
      i.session->velocity = {};
      i.session->colors.clear();
      i.session->approach_geometry.clear();
      i.session->approach_status.clear();
      i.session->manual_footprint.clear();
      i.session->footprint_frame.clear();
      i.session->live.footprint.reset();
      i.overlay_footprint_topic.clear();
      i.footprint_topic->setEditText({});
      i.manual_footprint->clear();
      i.footprint_frame->clear();
      i.auto_footprint->setChecked(true);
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
      if (config.mapGetBool("ApproachPreview", &on)) {
        i.session->show_approach_preview = on;
      }
      if (config.mapGetBool("ApproachLiveVelocity", &on)) {
        i.session->approach_use_live_velocity = on;
      }
      if (config.mapGetBool("RotateOrigin", &on)) {
        i.origin->setChecked(on);
      }
      if (config.mapGetBool("AutomaticFootprint", &on)) {i.auto_footprint->setChecked(on);}
      if (config.mapGetBool("ShowFootprint", &on)) {i.show_footprint->setChecked(on);}
      i.syncFootprint();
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
      i.syncApproachTopics();
      i.session->notify();
  });
}
}  // namespace nav2_collision_monitor_editor
PLUGINLIB_EXPORT_CLASS(nav2_collision_monitor_editor::EditorPanel, rviz_common::Panel)
