#ifndef NAV2_COLLISION_MONITOR_EDITOR__EDITOR_DISPLAY_HPP_
#define NAV2_COLLISION_MONITOR_EDITOR__EDITOR_DISPLAY_HPP_
#include <memory>

#include "rviz_common/display.hpp"


namespace nav2_collision_monitor_editor
{
class EditorDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  EditorDisplay();
  ~EditorDisplay() override;
  void reset() override;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  void render();
};
}  // namespace nav2_collision_monitor_editor
#endif  // NAV2_COLLISION_MONITOR_EDITOR__EDITOR_DISPLAY_HPP_
