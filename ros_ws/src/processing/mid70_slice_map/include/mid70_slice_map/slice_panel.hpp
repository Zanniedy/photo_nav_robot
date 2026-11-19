#pragma once

#include <memory>

#include <QDoubleSpinBox>
#include <QSlider>
#include <QWidget>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/float32.hpp"

namespace mid70_slice_map
{

class SlicePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SlicePanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onSliderChanged(int value);
  void onSpinChanged(double value);

private:
  void setHeight(double value);
  void publishHeight();

  QSlider * slider_{nullptr};
  QDoubleSpinBox * spin_{nullptr};
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr height_pub_;
  double height_{0.0};
};

}  // namespace mid70_slice_map
