#include "nav2_collision_monitor_editor/editor_widgets.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "QApplication"
#include "QClipboard"
#include "QComboBox"
#include "QDoubleSpinBox"
#include "QFormLayout"
#include "QHeaderView"
#include "QLabel"
#include "QMouseEvent"
#include "QPainter"
#include "QPushButton"
#include "QSignalBlocker"
#include "QSlider"
#include "QVBoxLayout"
#include "nav2_collision_monitor_editor/configuration_validator.hpp"
#include "nav2_collision_monitor_editor/polygon_geometry.hpp"


namespace nav2_collision_monitor_editor
{
namespace
{
QDoubleSpinBox * number(QWidget *parent, double value, double min = -1000, double max = 1000)
{
  auto *box = new QDoubleSpinBox(parent);
  box->setRange(min, max);
  box->setDecimals(4);
  box->setSingleStep(0.05);
  box->setValue(value);
  return box;
}
QPushButton * button(QHBoxLayout *row, const QString & label, std::function<void()> callback)
{
  auto *b = new QPushButton(label);
  row->addWidget(b);
  QObject::connect(b, &QPushButton::clicked, b, [callback]() {callback();});
  return b;
}
std::string dumpValue(const YAML::Node & node, ParameterType type)
{
  if (!node) {
    return "<unset>";
  }
  return type == ParameterType::String && node.IsScalar() ? node.Scalar() : YAML::Dump(node);
}
}  // namespace
ParameterTable::ParameterTable(QWidget *parent)
: QTableWidget(parent)
{
  setColumnCount(2);
  setHorizontalHeaderLabels({"Parameter", "Draft value"});
  horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  verticalHeader()->hide();
  setMinimumHeight(180);
  connect(this, &QTableWidget::itemChanged, this,
    [this](QTableWidgetItem *item)
    {
      if (item->column() != 1 || item->row() >= static_cast<int>(fields_.size())) {
        return;
      }
      const auto f = fields_[item->row()];
      try {
        YAML::Node value;
        if (f.type == ParameterType::String) {
          value = item->text().toStdString();
          value.SetTag("!");
        } else {
          value.reset(YAML::Load(item->text().toStdString()));
        }
        if (edited) {
          edited(f.key, value);
        }
      } catch (const std::exception & e) {
        item->setToolTip(e.what());
        item->setBackground(QColor(150, 40, 40, 90));
      }
          });
}
void ParameterTable::populate(const YAML::Node & node, const std::vector<Field> & fields)
{
  QSignalBlocker block(this);
  clearContents();
  fields_ = fields;
  setRowCount(static_cast<int>(fields.size()));
  for (std::size_t row = 0; row < fields.size(); ++row) {
    const auto & f = fields[row];
    auto value = parameter(node, f.key);
    const bool inherited = !value;
    if (!value) {
      value.reset(f.default_value);
    }
    auto *key = new QTableWidgetItem(QString::fromStdString(f.key));
    key->setFlags(key->flags() & ~Qt::ItemIsEditable);
    const auto help = QString::fromStdString(
        f.description + (f.runtime ? " Verified runtime callback; editor remains export-only." :
      " Requires lifecycle reconfiguration/restart."));
    key->setToolTip(help);
    key->setData(Qt::UserRole, help);
    setItem(row, 0, key);
    auto *item = new QTableWidgetItem(QString::fromStdString(dumpValue(value, f.type)));
    auto font = item->font();
    font.setItalic(inherited);
    item->setFont(font);
    item->setToolTip(
        help +
      (inherited ?
      "\nItalic: upstream default or absent; no parameter is inserted until edited." :
      ""));
    setItem(row, 1, item);
    if (f.key == "type" || f.key == "action_type" || f.type == ParameterType::Boolean) {
      auto *combo = new QComboBox();
      if (f.type == ParameterType::Boolean) {
        combo->addItems({"true", "false"});
      } else if (f.key == "action_type") {
        combo->addItems({"stop", "slowdown", "limit", "approach", "none"});
      } else if (parameter(node, "action_type")) {
        combo->addItems({"polygon", "circle", "velocity_polygon"});
      } else {
        combo->addItems({"scan", "pointcloud", "range", "polygon"});
      }
      auto text = QString::fromStdString(dumpValue(value, f.type));
      if (combo->findText(text) < 0) {
        combo->addItem(text);
      }
      combo->setCurrentText(text);
      combo->setToolTip(item->toolTip());
      setCellWidget(row, 1, combo);
      connect(combo, &QComboBox::currentTextChanged, this,
        [this, f](const QString & text)
        {
          auto value = f.type == ParameterType::Boolean ? YAML::Load(text.toStdString()) :
          YAML::Node(text.toStdString());
          if (f.type == ParameterType::String) {value.SetTag("!");}
          if (edited) {
            edited(f.key, value);
          }
              });
    } else {
      removeCellWidget(row, 1);
    }
  }
}
void ParameterTable::focusPath(const std::string & key)
{
  for (int row = 0; row < rowCount(); ++row) {
    if (item(row, 0)->text().toStdString() == key) {
      setCurrentCell(row, 1);
      scrollToItem(item(row, 1));
      return;
    }
  }
}
void ParameterTable::showIssues(
  const std::vector<ValidationResult> & results,
  const std::string & prefix)
{
  QSignalBlocker block(this);
  for (int row = 0; row < rowCount(); ++row) {
    item(row, 0)->setToolTip(item(row, 0)->data(Qt::UserRole).toString());
    item(row, 1)->setBackground(QBrush());
    for (const auto & result : results) {
      if (result.path != prefix + fields_[row].key) {continue;}
      if (result.severity != Severity::Information) {
        item(row, 1)->setBackground(result.severity == Severity::Error ?
          QColor(200, 50, 50, 70) : QColor(200, 150, 50, 60));
      }
      item(row,
          0)->setToolTip(item(row,
          0)->toolTip() + "\n" +
          QString::fromStdString(result.explanation + " " + result.suggestion));
    }
  }
}
GeometryWidget::GeometryWidget(EditorSession *session, QWidget *parent)
: QWidget(parent), session_(session)
{
  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  table_ = new QTableWidget(this);
  table_->setObjectName("geometryTable");
  table_->setColumnCount(2);
  table_->setHorizontalHeaderLabels({"X [m]", "Y [m]"});
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  layout->addWidget(table_);
  error_ = new QLabel(this);
  error_->setWordWrap(true);
  layout->addWidget(error_);
  auto *row = new QHBoxLayout;
  layout->addLayout(row);
  button(row, "+ Vertex",
    [this]()
    {
      auto points = session_->geometry();
      points.push_back({});
      session_->setGeometry(points);
         });
  button(row, "Delete",
    [this]()
    {
      auto points = session_->geometry();
      const int selected = table_->currentRow();
      if (selected >= 0 && selected < static_cast<int>(points.size())) {
        points.erase(points.begin() + selected);
        session_->setGeometry(points);
      }
         });
  button(row, "Copy",
    [this]()
    {
      QApplication::clipboard()->setText(
               QString::fromStdString(writePoints(session_->geometry()).as<std::string>()));
         });
  button(row, "Paste",
    [this]()
    {
      try {
        session_->setGeometry(
                 readPoints(YAML::Node(QApplication::clipboard()->text().toStdString())));
      } catch (const std::exception & e) {
        error_->setText(e.what());
      }
         });
  operation_ = new QComboBox(this);
  operation_->addItems({"Move (X,Y m)", "Rotate (X rad)", "Scale (X factor)", "Mirror across X",
      "Mirror across Y", "Reverse vertices", "Rectangle (X,Y m)",
      "Regular polygon (X radius, Y count)", "Offset (X m)", "Convex hull",
      "Bounding rectangle", "Enclosing circle at origin"});
  operation_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  operation_->setMinimumContentsLength(16);
  layout->addWidget(operation_);
  auto *values = new QHBoxLayout;
  layout->addLayout(values);
  x_ = number(this, 0.5);
  y_ = number(this, 4);
  values->addWidget(x_);
  values->addWidget(y_);
  button(values, "Apply",
    [this]()
    {
      try {
        auto points = session_->geometry();
        const double x = x_->value(), y = y_->value();
        switch (operation_->currentIndex()) {
          case 0:
            points = nav2_collision_monitor_editor::transform(points, {x, y}, 0);
            break;
          case 1:
            points = nav2_collision_monitor_editor::transform(points, {}, x, 1,
                                    session_->rotate_origin ? Point{} : centroid(points));
            break;
          case 2:
            points = nav2_collision_monitor_editor::transform(points, {}, 0, x, centroid(points));
            break;
          case 3:
            points = mirror(points, true);
            break;
          case 4:
            points = mirror(points, false);
            break;
          case 5:
            std::reverse(points.begin(), points.end());
            break;
          case 6:
            points = {{-x / 2, -y / 2}, {x / 2, -y / 2}, {x / 2, y / 2}, {-x / 2, y / 2}};
            break;
          case 7:
            points = regularPolygon(static_cast<std::size_t>(std::max(0.0, y)), x);
            break;
          case 8:
            {
              auto pieces = offsetPolygon(points, x);
              if (pieces.size() != 1) {
                throw std::runtime_error(
                       "Offset is empty or splits into multiple polygons; draft unchanged");
              }
              points = pieces.front();
              break;
            }
          case 9:
            points = convexHull(points);
            break;
          case 10:
            points = boundingRectangle(points);
            break;
          case 11:
            {
              double radius = enclosingRadius(points);
              session_->edit("Create enclosing circle",
              [this, radius](Configuration & c)
              {
                auto node = parameter(c.parameters(), session_->zone);
                setParameter(node, "type", YAML::Node("circle"));
                setParameter(node, "radius", doubleNode(radius));
                                });
              return;
            }
        }
        session_->setGeometry(points);
      } catch (const std::exception & e) {
        error_->setText(e.what());
      }
         });
  connect(table_, &QTableWidget::itemChanged, this,
    [this](QTableWidgetItem * changed_item)
    {
      (void)changed_item;
      try {
        Polygon points;
        for (int row = 0; row < table_->rowCount(); ++row) {
          bool x_ok, y_ok;
          double x = table_->item(row, 0)->text().toDouble(&x_ok);
          double y = table_->item(row, 1)->text().toDouble(&y_ok);
          if (!x_ok || !y_ok) {
            throw std::runtime_error("Coordinates must be numbers");
          }
          points.push_back({x, y});
        }
        session_->setGeometry(points);
      } catch (const std::exception & e) {
        error_->setText(e.what());
      }
          });
  connect(table_, &QTableWidget::currentCellChanged, this,
    [this](int row, int, int, int)
    {
      session_->vertex = row;
      session_->notify();
          });
}
void GeometryWidget::refresh()
{
  QSignalBlocker block(table_);
  auto points = session_->geometry();
  table_->setRowCount(points.size());
  for (std::size_t row = 0; row < points.size(); ++row) {
    table_->setItem(row, 0, new QTableWidgetItem(QString::number(points[row].x, 'g', 12)));
    table_->setItem(row, 1, new QTableWidgetItem(QString::number(points[row].y, 'g', 12)));
  }
  if (session_->vertex >= 0 && session_->vertex < table_->rowCount()) {
    table_->setCurrentCell(session_->vertex, 0);
  }
  QStringList errors;
  for (const auto & error : geometryErrors(points)) {
    errors << QString::fromStdString(error);
  }
  error_->setText(errors.join("; "));
  const bool circle = stringValue(session_->selectedGeometryNode(), "type") == "circle";
  setEnabled(!circle && !session_->zone.empty());
  setToolTip(circle ? "Circle is centered at the origin. Edit radius in zone properties or use "
                      "the viewport resize tool." :
                      "");
}
CoveragePlot::CoveragePlot(EditorSession *session, QWidget *parent)
: QWidget(parent), session_(session)
{
  setMinimumSize(200, 180);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setToolTip(
      "Click to preview a velocity. Colors show ordered selection; red hatching indicates no "
      "match. Rendering is sampled; validation partitions exact bounds.");
}
void CoveragePlot::paintEvent(QPaintEvent * event)
{
  (void)event;
  QPainter painter(this);
  painter.fillRect(rect(), palette().base());
  const auto zone = parameter(session_->draft.parameters(), session_->zone);
  if (stringValue(zone, "type") != "velocity_polygon") {
    painter.setPen(palette().text().color());
    painter.drawText(rect(), Qt::AlignCenter, "Select a velocity_polygon zone");
    return;
  }
  const auto names = identifiers(zone, "velocity_polygons");
  const bool holonomic = boolValue(zone, "holonomic");
  const auto envelope = session_->envelope;
  const double min_l = holonomic ? std::max(0.0, envelope.linear_min) : envelope.linear_min;
  const double max_l = envelope.linear_max;
  const QRect plot = rect().adjusted(42, 12, -10, -32);
  if (max_l <= min_l || envelope.theta_max <= envelope.theta_min) {
    return;
  }
  for (int x = 0; x < plot.width(); x += 4) {
    for (int y = 0; y < plot.height(); y += 4) {
      const double l = min_l + static_cast<double>(x) / plot.width() * (max_l - min_l);
      const double t = envelope.theta_max - static_cast<double>(y) / plot.height() *
        (envelope.theta_max - envelope.theta_min);
      const Velocity v{holonomic ? l * std::cos(direction) : l,
        holonomic ? l * std::sin(direction) : 0, t};
      auto selection = evaluateVelocity(zone, v, session_->draft.target);
      QColor color(150, 30, 30, 100);
      if (selection.selected) {
        auto index = std::find(names.begin(), names.end(), *selection.selected) - names.begin();
        color = QColor::fromHsv(static_cast<int>(index * 79) % 360, 160, 210, 170);
      }
      painter.fillRect(plot.x() + x, plot.y() + y, 4, 4, color);
    }
  }
  painter.setPen(palette().text().color());
  painter.drawRect(plot);
  painter.drawText(4, 5, width() - 8, 15, Qt::AlignLeft, "ω [rad/s]");
  painter.drawText(0, height() - 20, width(), 20, Qt::AlignCenter,
                   holonomic ? "speed [m/s] at direction slice" : "signed Vx [m/s]");
  painter.drawText(plot.bottomLeft() + QPoint(0, 16), QString::number(min_l));
  painter.drawText(plot.bottomRight() + QPoint(-22, 16), QString::number(max_l));
  painter.drawText(2, plot.top() + 14, QString::number(envelope.theta_max));
  painter.drawText(2, plot.bottom(), QString::number(envelope.theta_min));
}
void CoveragePlot::mousePressEvent(QMouseEvent *event)
{
  const QRect plot = rect().adjusted(42, 12, -10, -32);
  const auto point = event->pos();
  if (!plot.contains(point) || !picked) {
    return;
  }
  const bool holonomic =
    boolValue(parameter(session_->draft.parameters(), session_->zone), "holonomic");
  const auto e = session_->envelope;
  const double min_l = holonomic ? std::max(0.0, e.linear_min) : e.linear_min;
  const double l =
    min_l + static_cast<double>(point.x() - plot.x()) / plot.width() * (e.linear_max - min_l);
  const double t = e.theta_max - static_cast<double>(point.y() - plot.y()) / plot.height() *
    (e.theta_max - e.theta_min);
  picked({holonomic ? l * std::cos(direction) : l, holonomic ? l * std::sin(direction) : 0, t});
}
VelocityWidget::VelocityWidget(EditorSession *session, QWidget *parent)
: QWidget(parent), session_(session)
{
  auto *layout = new QVBoxLayout(this);
  auto *form = new QFormLayout;
  layout->addLayout(form);
  x_ = number(this, 0);
  y_ = number(this, 0);
  theta_ = number(this, 0);
  const std::vector<std::pair<QString, QDoubleSpinBox *>> inputs{
    {"Vx [m/s]", x_}, {"Vy [m/s]", y_}, {"ω [rad/s]", theta_}};
  for (const auto & input : inputs) {
    auto *row = new QHBoxLayout;
    auto *slider = new QSlider(Qt::Horizontal, this);
    slider->setRange(-200, 200);
    row->addWidget(slider);
    row->addWidget(input.second);
    form->addRow(input.first, row);
    connect(slider, &QSlider::valueChanged, input.second,
      [box = input.second](int value) {box->setValue(value / 100.0);});
    connect(input.second, qOverload<double>(&QDoubleSpinBox::valueChanged), slider,
      [slider](double value)
      {
        QSignalBlocker block(slider);
        slider->setValue(static_cast<int>(value * 100));
            });
    connect(input.second, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
      [this](double value)
      {
        (void)value;
        session_->velocity = {x_->value(), y_->value(), theta_->value()};
        session_->notify();
            });
  }
  auto *presets = new QComboBox(this);
  presets->addItems({"Stopped", "Forward", "Reverse", "Rotate left", "Rotate right",
      "Strafe left", "Strafe right"});
  layout->addWidget(presets);
  connect(presets, qOverload<int>(&QComboBox::activated), this,
    [this](int index)
    {
      const auto zone = parameter(session_->draft.parameters(), session_->zone);
      if (index >= 5 && !boolValue(zone, "holonomic")) {
        return;
      }
      const std::vector<Velocity> values{{}, {0.3, 0, 0}, {-0.3, 0, 0},
        {0, 0, 0.5}, {0, 0, -0.5}, {0, 0.3, 0},
        {0, -0.3, 0}};
      session_->velocity = values.at(index);
      session_->notify();
          });
  presets->setObjectName("velocityPresets");
  result_ = new QLabel(this);
  result_->setWordWrap(true);
  result_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  layout->addWidget(result_);
  auto *envelope = new QFormLayout;
  layout->addLayout(envelope);
  for (const auto & range : std::vector<std::pair<QString, double *>>{
      {"Envelope linear min", &session_->envelope.linear_min},
      {"Envelope linear max", &session_->envelope.linear_max},
      {"Envelope ω min", &session_->envelope.theta_min},
      {"Envelope ω max", &session_->envelope.theta_max}})
  {
    auto *box = number(this, *range.second);
    envelope->addRow(range.first, box);
    connect(box, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
      [this, value = range.second](double v)
      {
        *value = v;
        session_->notify();
            });
  }
  auto *direction = number(this, 0, -std::acos(-1.0), std::acos(-1.0));
  envelope->addRow("Holonomic direction slice [rad]", direction);
  plot_ = new CoveragePlot(session_, this);
  layout->addWidget(plot_);
  plot_->picked = [this](Velocity v)
    {
      session_->velocity = v;
      session_->notify();
    };
  connect(direction, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
    [this](double value)
    {
      plot_->direction = value;
      plot_->update();
          });
}
void VelocityWidget::refresh()
{
  QSignalBlocker bx(x_), by(y_), bt(theta_);
  x_->setValue(session_->velocity.x);
  y_->setValue(session_->velocity.y);
  theta_->setValue(session_->velocity.theta);
  const auto zone = parameter(session_->draft.parameters(), session_->zone);
  const bool holonomic = boolValue(zone, "holonomic");
  y_->setEnabled(holonomic);
  auto *presets = findChild<QComboBox *>("velocityPresets");
  presets->setItemData(5, holonomic ? QVariant() : QVariant(0), Qt::UserRole - 1);
  presets->setItemData(6, holonomic ? QVariant() : QVariant(0), Qt::UserRole - 1);
  auto selection = evaluateVelocity(zone, session_->velocity, session_->draft.target,
                                    session_->previous_selection[session_->zone]);
  session_->previous_selection[session_->zone] = selection.selected;
  QStringList matches;
  for (const auto & name : selection.matches) {
    matches << QString::fromStdString(name);
  }
  QString text = QString(
                     "OFFLINE SIMULATION\nV=(%1, %2, %3)\nSpeed=%4 m/s, direction=%5 "
                     "rad\nMatches in priority order: %6\nSelected: %7%8")
    .arg(session_->velocity.x)
    .arg(session_->velocity.y)
    .arg(session_->velocity.theta)
    .arg(selection.speed)
    .arg(selection.direction)
    .arg(matches.join(", "))
    .arg(QString::fromStdString(selection.selected.value_or("none")))
    .arg(selection.retained ? " (retained after no match)" : "");
  if (stringValue(zone, "type") == "velocity_polygon") {
    try {
      auto coverage = analyzeCoverage(zone, session_->envelope);
      text += QString(
                  "\nPartition probes: %1; uncovered %2; overlaps %3\nStationary: %4; last range "
                  "covers envelope: %5")
        .arg(coverage.samples)
        .arg(coverage.uncovered)
        .arg(coverage.overlapping)
        .arg(coverage.stationary ? "covered" : "uncovered")
        .arg(coverage.last_covers_envelope ? "yes" : "no");
    } catch (const std::exception & e) {
      text += "\n" + QString::fromUtf8(e.what());
    }
  }
  result_->setText(text);
  plot_->update();
}
}  // namespace nav2_collision_monitor_editor
