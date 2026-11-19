#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float32.hpp"

namespace mid70_slice_map
{

class SliceMapNode : public rclcpp::Node
{
public:
  SliceMapNode()
  : Node("mid70_slice_map")
  {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/zhao_lio/map");
    output_topic_ = declare_parameter<std::string>("output_topic", "/mid70/slice_map");
    height_topic_ = declare_parameter<std::string>("height_topic", "/mid70/slice_height");
    slice_height_ = declare_parameter<double>("slice_height", 0.0);
    slice_thickness_ = declare_parameter<double>("slice_thickness", 0.12);
    resolution_ = declare_parameter<double>("resolution", 0.10);
    range_limit_ = declare_parameter<double>("range_limit", 80.0);

    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, cloud_qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) { on_cloud(*message); });
    height_sub_ = create_subscription<std_msgs::msg::Float32>(
      height_topic_, 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr message) {
        slice_height_ = static_cast<double>(message->data);
        publish_slice();
      });
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic_, cloud_qos);

    RCLCPP_INFO(get_logger(), "slice map ready: cloud=%s output=%s height=%s", cloud_topic_.c_str(),
      output_topic_.c_str(), height_topic_.c_str());
  }

private:
  struct Point
  {
    float x;
    float y;
    float z;
  };

  void on_cloud(const sensor_msgs::msg::PointCloud2 & message)
  {
    std::vector<Point> points;
    points.reserve(static_cast<size_t>(message.width) * message.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
    for (uint32_t i = 0; i < message.width * message.height; ++i, ++x, ++y, ++z) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
        continue;
      }
      if (std::hypot(*x, *y) > range_limit_) {
        continue;
      }
      points.push_back(Point{*x, *y, *z});
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      frame_id_ = message.header.frame_id.empty() ? "odom" : message.header.frame_id;
      stamp_ = message.header.stamp;
      points_ = std::move(points);
    }
    publish_slice();
  }

  void publish_slice()
  {
    std::vector<Point> points;
    std::string frame_id;
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (points_.empty()) {
        return;
      }
      points = points_;
      frame_id = frame_id_;
      stamp = stamp_;
    }

    const double thickness = std::max(slice_thickness_, 0.001);
    const double resolution = std::max(resolution_, 0.01);
    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float max_y = std::numeric_limits<float>::lowest();
    for (const auto & point : points) {
      min_x = std::min(min_x, point.x);
      min_y = std::min(min_y, point.y);
      max_x = std::max(max_x, point.x);
      max_y = std::max(max_y, point.y);
    }
    if (!(min_x < max_x && min_y < max_y)) {
      return;
    }

    const double origin_x = std::floor(static_cast<double>(min_x) / resolution) * resolution;
    const double origin_y = std::floor(static_cast<double>(min_y) / resolution) * resolution;
    const auto width = static_cast<uint32_t>(std::ceil((max_x - origin_x) / resolution)) + 1;
    const auto height = static_cast<uint32_t>(std::ceil((max_y - origin_y) / resolution)) + 1;
    if (width == 0 || height == 0 || static_cast<uint64_t>(width) * height > 16000000ULL) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "slice grid is too large");
      return;
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp;
    grid.header.frame_id = frame_id;
    grid.info.resolution = static_cast<float>(resolution);
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(static_cast<size_t>(width) * height, 0);

    const double half = thickness * 0.5;
    size_t selected = 0;
    for (const auto & point : points) {
      if (std::abs(static_cast<double>(point.z) - slice_height_) > half) {
        continue;
      }
      const auto ix = static_cast<int>(std::floor((point.x - origin_x) / resolution));
      const auto iy = static_cast<int>(std::floor((point.y - origin_y) / resolution));
      if (ix < 0 || iy < 0 || ix >= static_cast<int>(width) || iy >= static_cast<int>(height)) {
        continue;
      }
      grid.data[static_cast<size_t>(iy) * width + static_cast<size_t>(ix)] = 100;
      ++selected;
    }
    map_pub_->publish(grid);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "height=%.2f m, selected=%zu, grid=%ux%u", slice_height_, selected, width, height);
  }

  std::string cloud_topic_;
  std::string output_topic_;
  std::string height_topic_;
  double slice_height_{0.0};
  double slice_thickness_{0.12};
  double resolution_{0.10};
  double range_limit_{80.0};
  std::mutex mutex_;
  std::vector<Point> points_;
  std::string frame_id_;
  builtin_interfaces::msg::Time stamp_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr height_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
};

}  // namespace mid70_slice_map

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mid70_slice_map::SliceMapNode>());
  rclcpp::shutdown();
  return 0;
}
