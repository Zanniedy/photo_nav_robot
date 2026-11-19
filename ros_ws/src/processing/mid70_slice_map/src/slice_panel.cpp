#include "mid70_slice_map/slice_panel.hpp"

#include <cmath>

#include <QFormLayout>
#include <QLabel>
#include <QSignalBlocker>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace mid70_slice_map
{

SlicePanel::SlicePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QFormLayout;
  slider_ = new QSlider(Qt::Horizontal, this);
  slider_->setRange(-300, 300);
  slider_->setSingleStep(1);
  slider_->setPageStep(10);
  spin_ = new QDoubleSpinBox(this);
  spin_->setRange(-3.0, 3.0);
  spin_->setDecimals(2);
  spin_->setSingleStep(0.01);
  spin_->setSuffix(" m");
  layout->addRow(new QLabel("Slice height", this), spin_);
  layout->addRow(new QLabel("Drag", this), slider_);
  setLayout(layout);

  connect(slider_, &QSlider::valueChanged, this, &SlicePanel::onSliderChanged);
  connect(spin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &SlicePanel::onSpinChanged);
  setHeight(0.0);
}

void SlicePanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    return;
  }
  node_ = abstraction->get_raw_node();
  height_pub_ = node_->create_publisher<std_msgs::msg::Float32>("/mid70/slice_height", 10);
  publishHeight();
}

void SlicePanel::onSliderChanged(int value)
{
  setHeight(static_cast<double>(value) / 100.0);
}

void SlicePanel::onSpinChanged(double value)
{
  setHeight(value);
}

void SlicePanel::setHeight(double value)
{
  height_ = std::clamp(value, -3.0, 3.0);
  {
    const QSignalBlocker block(slider_);
    slider_->setValue(static_cast<int>(std::lround(height_ * 100.0)));
  }
  {
    const QSignalBlocker block(spin_);
    spin_->setValue(height_);
  }
  publishHeight();
  Q_EMIT configChanged();
}

void SlicePanel::publishHeight()
{
  if (!height_pub_) {
    return;
  }
  std_msgs::msg::Float32 message;
  message.data = static_cast<float>(height_);
  height_pub_->publish(message);
}

void SlicePanel::load(const rviz_common::Config & config)
{
  float value = 0.0F;
  if (config.mapGetFloat("Height", &value)) {
    setHeight(value);
  }
}

void SlicePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Height", static_cast<float>(height_));
}

}  // namespace mid70_slice_map

PLUGINLIB_EXPORT_CLASS(mid70_slice_map::SlicePanel, rviz_common::Panel)
