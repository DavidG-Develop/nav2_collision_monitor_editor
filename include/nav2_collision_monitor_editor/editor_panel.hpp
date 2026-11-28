#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_PANEL_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_PANEL_HPP_
#include <memory>

#include "rviz_common/panel.hpp"


namespace nav2_collision_monitor_editor
{
class EditorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit EditorPanel(QWidget * parent = nullptr);
  ~EditorPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_PANEL_HPP_
