#ifndef SHUTTLE_GAZEBO_TF_MONITOR_PANEL_HPP
#define SHUTTLE_GAZEBO_TF_MONITOR_PANEL_HPP

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <QLabel>
#include <QVBoxLayout>
#include <QTimer>
#include <memory>

namespace shuttle_gazebo
{

class TfMonitorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit TfMonitorPanel(QWidget * parent = nullptr);
  ~TfMonitorPanel() override;

private slots:
  void updateTfDisplay();

private:
  QLabel * tf_label_;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

} // namespace shuttle_gazebo

#endif // SHUTTLE_GAZEBO_TF_MONITOR_PANEL_HPP