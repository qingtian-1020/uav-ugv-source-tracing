#include "plume_panel.hpp"

#include <exception>
#include <memory>
#include <string>

#include <pluginlib/class_list_macros.hpp>

#include <QHBoxLayout>
#include <QVBoxLayout>

#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace plume_panel
{

PlumePanel::PlumePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * row = new QHBoxLayout;
  button_ = new QPushButton(QString::fromUtf8("隐藏羽流"));
  button_->setMinimumHeight(28);
  row->addWidget(button_, 1);

  status_ = new QLabel(QString::fromUtf8("连接中…"));
  status_->setMinimumWidth(72);
  status_->setStyleSheet("color:#63788b;");
  row->addWidget(status_);

  auto * hint = new QLabel(
    QString::fromUtf8("只切换 RViz 里的云团；GADEN 播放与传感器读数不受影响"));
  hint->setWordWrap(true);
  hint->setStyleSheet("color:#7a8d9c; font-size:11px;");

  auto * layout = new QVBoxLayout;
  layout->addLayout(row);
  layout->addWidget(hint);
  setLayout(layout);

  connect(button_, &QPushButton::clicked, this, &PlumePanel::toggle);

  timer_ = new QTimer(this);
  timer_->setInterval(100);
  connect(timer_, &QTimer::timeout, this, &PlumePanel::spinOnce);
}

PlumePanel::~PlumePanel()
{
  if (timer_) {
    timer_->stop();
  }
  client_.reset();
  node_.reset();
}

void PlumePanel::onInitialize()
{
  // 复用 RViz 自己的 rclcpp 节点，而不是新建一个。
  //
  // 新建节点会踩一个很隐蔽的坑：launch 给 rviz2 传的是
  // `--ros-args -r __node:=rviz2`，这是**进程级**重映射，会把面板里
  // `Node("plume_panel")` 也一起改名成 rviz2。现象是 `ros2 node list`
  // 里出现两个 /rviz2、却怎么都找不到 /plume_panel，看上去像插件没加载。
  // 挂到 RViz 节点上还顺带省掉了自己的 spin 线程。
  auto * context = getDisplayContext();
  if (!context) {
    status_->setText(QString::fromUtf8("无显示上下文"));
    return;
  }
  auto abstraction = context->getRosNodeAbstraction().lock();
  if (!abstraction) {
    status_->setText(QString::fromUtf8("无 ROS 节点"));
    return;
  }
  node_ = abstraction->get_raw_node();
  if (!node_) {
    status_->setText(QString::fromUtf8("无 ROS 节点"));
    return;
  }
  client_ = node_->create_client<std_srvs::srv::SetBool>("/plume_viz/set_enabled");
  timer_->start();
}

void PlumePanel::refreshText()
{
  button_->setText(enabled_ ? QString::fromUtf8("隐藏羽流")
                            : QString::fromUtf8("显示羽流"));
  status_->setText(enabled_ ? QString::fromUtf8("显示中")
                            : QString::fromUtf8("已隐藏"));
}

void PlumePanel::spinOnce()
{
  // 节点是 RViz 的，它的 executor 已经在 spin，这里只负责刷新按钮状态。
  const bool ready = client_ && client_->service_is_ready();
  button_->setEnabled(ready);
  if (!ready) {
    status_->setText(QString::fromUtf8("服务未就绪"));
  } else if (!waiting_) {
    status_->setText(enabled_ ? QString::fromUtf8("显示中")
                              : QString::fromUtf8("已隐藏"));
  }
}

void PlumePanel::toggle()
{
  send(!enabled_);
}

void PlumePanel::send(bool enable)
{
  if (!client_ || !client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = enable;
  waiting_ = true;
  status_->setText(QString::fromUtf8("…"));
  client_->async_send_request(
    req,
    [this, enable](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      waiting_ = false;
      try {
        auto res = future.get();
        if (res->success) {
          enabled_ = enable;
          refreshText();
        } else {
          status_->setText(QString::fromStdString(res->message));
        }
      } catch (const std::exception &) {
        status_->setText(QString::fromUtf8("调用失败"));
      }
    });
}

void PlumePanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  int value = 1;
  if (config.mapGetInt("enabled", &value)) {
    enabled_ = value != 0;
  }
  refreshText();
}

void PlumePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("enabled", enabled_ ? 1 : 0);
}

}  // namespace plume_panel

PLUGINLIB_EXPORT_CLASS(plume_panel::PlumePanel, rviz_common::Panel)
