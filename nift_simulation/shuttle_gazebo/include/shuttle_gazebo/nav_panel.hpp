#ifndef SHUTTLE_GAZEBO_NAV_PANEL_HPP
#define SHUTTLE_GAZEBO_NAV_PANEL_HPP

#ifndef Q_MOC_RUN
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#endif

#include <QPushButton>
#include <QVBoxLayout>
#include <QLabel>

namespace shuttle_gazebo
{

class NavPanel : public rviz_common::Panel
{
  Q_OBJECT 

public:
  explicit NavPanel(QWidget * parent = nullptr);
  ~NavPanel() override;

protected Q_SLOTS:
  void onStartButtonClicked();

protected:
  void telemetryCallback(const std_msgs::msg::String::SharedPtr msg);
  QPushButton * start_button_;
  QLabel * telemetry_label_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr telemetry_sub_;
};

} // namespace shuttle_gazebo

#endif // SHUTTLE_GAZEBO_NAV_PANEL_HPP