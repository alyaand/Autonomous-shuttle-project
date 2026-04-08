#include "shuttle_gazebo/node_checker_panel.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <QString>

namespace shuttle_gazebo
{

NodeCheckerPanel::NodeCheckerPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  QVBoxLayout * layout = new QVBoxLayout;

  // Use a read-only text edit so it can scroll if you have a lot of nodes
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

  // Setup ROS node and subscriber
  node_ = rclcpp::Node::make_shared("rviz_node_checker_panel");
  diag_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10,
    std::bind(&NodeCheckerPanel::diagnosticCallback, this, std::placeholders::_1)
  );

  // Timer to flush ROS callbacks and update UI
  QTimer * timer = new QTimer(this);
  connect(timer, SIGNAL(timeout()), this, SLOT(updateUi()));
  timer->start(200); // 5 Hz UI update is plenty
}

NodeCheckerPanel::~NodeCheckerPanel() {}

void NodeCheckerPanel::diagnosticCallback(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  // Update our map with the latest status levels
  for (const auto & status : msg->status) {
    status_map_[status.name] = status.level;
  }
}

void NodeCheckerPanel::updateUi()
{
  rclcpp::spin_some(node_);

  std::lock_guard<std::mutex> lock(map_mutex_);
  
  if (status_map_.empty()) {
    return; // Don't overwrite the "Waiting" message until we get data
  }

  QString html = "<b>System Health:</b><br><br>";
  html += "<table width='100%'>";

  for (const auto & [name, level] : status_map_) {
    QString color;
    QString icon;
    
    // Map the diagnostic levels to colors and icons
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

    // Format as a table row for clean alignment
    html += QString("<tr><td width='20' style='color: %1; font-size: 16px;'>%2</td>")
            .arg(color, icon);
    html += QString("<td>%1</td></tr>").arg(QString::fromStdString(name));
  }

  html += "</table>";
  text_display_->setHtml(html);
}

} // namespace shuttle_gazebo

PLUGINLIB_EXPORT_CLASS(shuttle_gazebo::NodeCheckerPanel, rviz_common::Panel)