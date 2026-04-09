/*
 * File: nav_panel.hpp
 * Author: Kane Weng
 * Date: Mar 21, 2026
 *
 * Description:
 * Header file for the NiFT shuttle's custom RViz 2 navigation panel. 
 * This GUI plugin provides operators with a direct interface to interact 
 * with and monitor the autonomous navigation stack directly from within 
 * the RViz visualization environment.
 *
 * Key Features:
 * - One-Click Activation: Provides a UI button linked to the 
 * 'start_navigation' service to safely trigger the WaypointFollowerGlobal node.
 * - Live Telemetry Feed: Subscribes to the '/nav_telemetry' topic and 
 * updates the panel display with real-time metrics (e.g., target speed, 
 * cross-track error, distance to goal).
 *
 * Usage:
 * Compiled automatically as a pluginlib export. In RViz 2, navigate to 
 * Panels -> Add New Panel -> shuttle_gazebo -> NavPanel.
 */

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