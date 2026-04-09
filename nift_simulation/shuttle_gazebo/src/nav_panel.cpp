/*
 * File: nav_panel.cpp
 * Author: Kane Weng
 * Date: Mar 21, 2026
 *
 * Description:
 * Implementation of the NavPanel RViz 2 plugin. This file handles the Qt GUI 
 * initialization, ROS 2 node creation, and the threading logic required to 
 * safely bridge asynchronous ROS callbacks (like telemetry updates) with the 
 * synchronous Qt UI thread.
 *
 * Key Features:
 * - Qt/ROS Integration: Safely updates the GUI using QMetaObject::invokeMethod
 * to prevent cross-thread UI crashes when receiving ROS telemetry messages.
 * - Service Client Logic: Manages the state of the "Start Navigation" button,
 * disabling it and providing visual UI feedback when the service is called 
 * or if the server is unreachable.
 *
 * Usage:
 * Compiled as part of the shuttle_gazebo pluginlib library.
 */

#include "shuttle_gazebo/nav_panel.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <QTimer>

namespace shuttle_gazebo
{

NavPanel::NavPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  QVBoxLayout * layout = new QVBoxLayout;
  // START BUTTON
  start_button_ = new QPushButton("Start Navigation");
  start_button_->setStyleSheet("background-color: #4e2ecc; color: white; font-weight: bold; padding: 10px;");
  layout->addWidget(start_button_);

  // TELEMETRY DISPLAY
  telemetry_label_ = new QLabel("Waiting for telemetry...");
  telemetry_label_->setStyleSheet(
    "font-family: monospace; "
    "background-color: #2c3e50; "
    "color: #ecf0f1; "
    "padding: 10px; "
    "border-radius: 5px;"
  );
  layout->addWidget(telemetry_label_);

  setLayout(layout);

  connect(start_button_, SIGNAL(clicked()), this, SLOT(onStartButtonClicked()));

  node_ = rclcpp::Node::make_shared("rviz_nav_panel_node");
  nav_client_ = node_->create_client<std_srvs::srv::Trigger>("/start_navigation");
  telemetry_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/nav_telemetry", 10,
    std::bind(&NavPanel::telemetryCallback, this, std::placeholders::_1)
  );

  // TIMER BLOCK
  QTimer * spin_timer = new QTimer(this);
  connect(spin_timer, &QTimer::timeout, this, [this]() {
    rclcpp::spin_some(node_);
  });
  spin_timer->start(50);
}

NavPanel::~NavPanel() {}

void NavPanel::telemetryCallback(const std_msgs::msg::String::SharedPtr msg)
{
  // Safely update the UI from the ROS thread
  QString text = QString::fromStdString(msg->data);
  QMetaObject::invokeMethod(telemetry_label_, "setText", Qt::QueuedConnection, Q_ARG(QString, text));
}

void