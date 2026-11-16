#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "zhao_lio_pointcloud_preprocessor/optimizer.hpp"

namespace zhao_lio_pointcloud_preprocessor {

class PointCloudPreprocessorNode : public rclcpp::Node {
 public:
  PointCloudPreprocessorNode()
      : Node("zhao_lio_pointcloud_preprocessor"),
        input_topic_(declare_parameter<std::string>("input_topic", "/input/lidar")),
        output_topic_(declare_parameter<std::string>("output_topic", "/zhao_lio_x5/points/optimized")),
        optimizer_(OptimizerConfig{
            declare_parameter<double>("min_range", 0.3),
            declare_parameter<double>("max_range", 100.0),
            declare_parameter<double>("voxel_size", 0.10)}) {
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, rclcpp::SensorDataQoS());
    subscriber_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
          try {
            auto optimized = optimizer_.optimize(*message);
            publisher_->publish(std::move(optimized));
          } catch (const std::exception& error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "point cloud optimization failed: %s", error.what());
          }
        });
    RCLCPP_INFO(get_logger(), "point cloud optimizer: %s -> %s", input_topic_.c_str(), output_topic_.c_str());
  }

 private:
  std::string input_topic_;
  std::string output_topic_;
  PointCloudOptimizer optimizer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscriber_;
};

}  // namespace zhao_lio_pointcloud_preprocessor

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<zhao_lio_pointcloud_preprocessor::PointCloudPreprocessorNode>());
  rclcpp::shutdown();
  return 0;
}
