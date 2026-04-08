#ifndef SHUTTLE_GAZEBO_NODE_CHECKER_PANEL_HPP
#define SHUTTLE_GAZEBO_NODE_CHECKER_PANEL_HPP

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include <QVBoxLayout>
#include <QTextEdit>
#include <QTimer>
#include <map>
#include <string>
#include <mutex>
#include <utility> // For std::pair

namespace shuttle_gazebo
{

class NodeCheckerPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit NodeCheckerPanel(QWidget * parent = nullptr);
  ~NodeCheckerPanel() override;

private slots:
  void updateUi();

private:
  void diagnosticCallback(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg);

  QTextEdit * text_display_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;

  // UPDATED: Now stores both the Status Level (int8_t) and the Message (std::string)
  std::map<std::string, std::pair<int8_t, std::string>> status_map_;
  std::mutex map_mutex_;
};

} // namespace shuttle_gazebo

#endif // SHUTTLE_GAZEBO_NODE_CHECKER_PANEL_HPP