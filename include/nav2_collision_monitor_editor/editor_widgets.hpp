#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_WIDGETS_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_WIDGETS_HPP_
#include <functional>
#include <string>
#include <vector>

#include "QPointer"
#include "QTableWidget"
#include "QWidget"
#include "nav2_collision_monitor_editor/compatibility.hpp"
#include "nav2_collision_monitor_editor/editor_session.hpp"


class QDoubleSpinBox;
class QComboBox;
class QLabel;
namespace nav2_collision_monitor_editor
{
class ParameterTable : public QTableWidget
{
public:
  explicit ParameterTable(QWidget *parent = nullptr);
  void populate(const YAML::Node & node, const std::vector<Field> & fields);
  std::function<void(const std::string &, const YAML::Node &)> edited;
  void focusPath(const std::string & key);
  void showIssues(const std::vector<ValidationResult> & results, const std::string & prefix);

private:
  std::vector<Field> fields_;
};
class GeometryWidget : public QWidget
{
public:
  explicit GeometryWidget(EditorSession *session, QWidget *parent = nullptr);
  void refresh();

private:
  QPointer<EditorSession> session_;
  QTableWidget *table_;
  QComboBox *operation_;
  QDoubleSpinBox *x_;
  QDoubleSpinBox *y_;
  QLabel *error_;
};
class CoveragePlot : public QWidget
{
public:
  explicit CoveragePlot(EditorSession *session, QWidget *parent = nullptr);
  std::function<void(Velocity)> picked;
  double direction{0};

protected:
  void paintEvent(QPaintEvent *event) override;
  void mousePressEvent(QMouseEvent *event) override;

private:
  QPointer<EditorSession> session_;
};
class VelocityWidget : public QWidget
{
public:
  explicit VelocityWidget(EditorSession *session, QWidget *parent = nullptr);
  void refresh();

private:
  QPointer<EditorSession> session_;
  QDoubleSpinBox *x_;
  QDoubleSpinBox *y_;
  QDoubleSpinBox *theta_;
  QLabel *result_;
  CoveragePlot *plot_;
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_WIDGETS_HPP_
