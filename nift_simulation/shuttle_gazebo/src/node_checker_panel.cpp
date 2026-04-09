/*
 * File: node_checker_panel.cpp
 * Author: Kane Weng
 * Date: Apr 7, 2026
 *
 * Description:
 * Implementation of the NodeCheckerPanel RViz 2 plugin. This file manages the 
 * parsing of standard ROS 2 diagnostic arrays, applying thread-safe locks, and 
 * dynamically generating an HTML table to visually represent the health state 
 * of the system.
 *
 * Key Features:
 * - Dynamic HTML Formatting: Maps standard diagnostic byte levels (OK, WARN, ERROR) 
 * to distinct colors and icons (Green Circle, Yellow Triangle, Red Cross) for 
 * immediate visual feedback.
 * - Smart Context Display: Automatically expands failing or warning nodes to show 
 * the specific error message, while keeping healthy nodes clean and compact.
 *
 * Usage:
 * Compiled as part of the shuttle_gazebo pluginlib library.
 */

#include "shuttle_gazebo/node_checker_panel.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <QString>

namespace shuttle_gazebo
{

NodeCheckerPanel::NodeCheckerPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  QVBoxLayout * layout = new QVBoxLayout;

  text_display_ = new QTextEdit();
  text_display_->setReadOnly(true);
  text_display_->setStyleSheet(
    "font-family: monospace; "
    "background-color: #2c3e50; "
    "color: #ecf0f1; "
    "padding: 5px; "
    "border-radius: 5px;"
  );
  text_display_->setHtml("Waiting for /diagnostics...");
  layout->addWidget(text_display_);

  setLayout(layout);

  node_ = rclcpp::Node::make_shared("rviz_node_checker_panel");
  diag_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10,
    std::bind(&NodeCheckerPanel::diagnosticCallback, this, std::placeholders::_1)
  );

  QTimer * timer = new QTimer(this);
  connect(timer, SIGNAL(timeout()), this, SLOT(updateUi()));
  timer->start(200); 
}

NodeCheckerPanel::~NodeCheckerPanel() {}

void NodeCheckerPanel::diagnosticCallback(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  // UPDATED: Store both the level and the message
  for (const auto & status : msg->status) {
    status_map_[status.name] = {status.level, status.message};
  }
}

void NodeCheckerPanel::updateUi()
{
  rclcpp::spin_some(node_);

  std::lock_guard<std::mutex> lock(map_mutex_);
  
  if (status_map_.empty()) {
    return; 
  }

  QString html = "<b>System Health:</b><br><br>";
  html += "<table width='100%' cellspacing='0' cellpadding='2'>";

  for (const auto & [name, data] : status_map_) {
    int8_t level = data.first;
    std::string message = data.second;
    
    QString color;
    QString icon;
    
    switch (level) {
      case diagnostic_msgs::msg::DiagnosticStatus::OK:
        color = "#2ecc71"; // Green
        icon = "&#9679;";  // Circle
        break;
      case diagnostic_msgs::msg::DiagnosticStatus::WARN:
        color = "#f1c40f"; // Yellow
        icon = "&#9650;";  // Triangle
        break;
      case diagnostic_msgs::msg::DiagnosticStatus::ERROR:
        color = "#e74c3c"; // Red
        icon = "&#10006;"; // Cross
        break;
      case diagnostic_msgs::msg::DiagnosticStatus::STALE:
      default:
        color = "#95a5a6"; // Gray
        icon = "&#63;";    // Question mark
        break;
    }

    // Use valign='top' so the icon aligns with the top row of text
    html += QString("<tr><td width='20' valign='top' style='color: %1; font-size: 16px;'>%2</td>")
            .arg(color, icon);

    // UPDATED: If OK, just print the name. If Warning/Error, print name AND the error message below it.
    if (level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        html += QString("<td valign='top'>%1</td></tr>").arg(QString::fromStdString(name));
    } else {
        html += QString("<td valign='top'>%1<br><span style='color: #bdc3c7; font-size: 11px;'><i>↳ %2</i></span></td></tr>")
                .arg(QString::fromStdString(name), QString::fromStdString(message));
    }
  }

  html += "</table>";
  text_display_->setHtml(html);
}

} // namespace shuttle_gazebo

PLUGINLIB_EXPORT_CLASS(shuttle_gazebo::NodeCheckerPanel, rviz_common::Panel)