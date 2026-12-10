#ifndef PLUME_PANEL__PLUME_PANEL_HPP_
#define PLUME_PANEL__PLUME_PANEL_HPP_

#include <memory>

#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace plume_panel
{

/// RViz 面板：一键显示/隐藏羽流云团。
///
/// 只调 /plume_viz/set_enabled（std_srvs/SetBool），不碰 GADEN 播放器 ——
/// 播放器一停，传感器读数就冻结在最后一帧，那是"改实验条件"，不是"关显示"。
class PlumePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PlumePanel(QWidget * parent = nullptr);
  ~PlumePanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void toggle();
  void spinOnce();

private:
  void send(bool enable);
  void refreshText();

  QPushButton * button_{nullptr};
  QLabel * status_{nullptr};
  QTimer * timer_{nullptr};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;
  bool enabled_{true};
  bool waiting_{false};
};

}  // namespace plume_panel

#endif  // PLUME_PANEL__PLUME_PANEL_HPP_
