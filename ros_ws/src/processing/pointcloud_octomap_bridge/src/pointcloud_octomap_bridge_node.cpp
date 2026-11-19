#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include <octomap/OcTree.h>
#include <octomap/Pointcloud.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class PointCloudOctomapBridge final : public rclcpp::Node {
public:
  PointCloudOctomapBridge()
      : Node("pointcloud_octomap_bridge"),
        input_topic_(declare_parameter<std::string>(
            "input_topic", "/zhao_lio_x5/points/optimized")),
        output_topic_(declare_parameter<std::string>(
            "output_topic", "/octomap_binary")),
        world_frame_(declare_parameter<std::string>("world_frame", "lio_odom")),
        resolution_(declare_parameter<double>("resolution", 0.10)),
        min_range_(declare_parameter<double>("min_range", 0.30)),
        max_range_(declare_parameter<double>("max_range", 20.0)),
        max_update_range_(declare_parameter<double>("max_update_range", 8.0)),
        publish_period_(declare_parameter<double>("publish_period", 1.0)),
        tf_timeout_(declare_parameter<double>("tf_timeout", 0.10)),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tree_(std::make_unique<octomap::OcTree>(resolution_)) {
    if (resolution_ <= 0.0 || min_range_ < 0.0 || max_range_ <= min_range_ ||
        max_update_range_ <= min_range_ ||
        publish_period_ <= 0.0) {
      throw std::invalid_argument("invalid OctoMap bridge parameters");
    }

    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&PointCloudOctomapBridge::cloud_callback, this,
                  std::placeholders::_1));
    map_publisher_ = create_publisher<octomap_msgs::msg::Octomap>(
        output_topic_, rclcpp::QoS(1).transient_local().reliable());
    publish_timer_ = create_wall_timer(
        std::chrono::duration<double>(publish_period_),
        std::bind(&PointCloudOctomapBridge::publish_map, this));

    RCLCPP_INFO(get_logger(),
                "%s -> %s, frame=%s resolution=%.3f range=[%.2f, %.2f]",
                input_topic_.c_str(), output_topic_.c_str(), world_frame_.c_str(),
                resolution_, min_range_, max_range_);
    RCLCPP_INFO(get_logger(), "current-frame horizontal update range=%.2fm",
                max_update_range_);
  }

private:
  void cloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
    if (cloud->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "PointCloud2 has no frame_id");
      return;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(
          world_frame_, cloud->header.frame_id, cloud->header.stamp,
          rclcpp::Duration::from_seconds(tf_timeout_));
    } catch (const tf2::TransformException &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "TF %s <- %s unavailable: %s", world_frame_.c_str(),
                           cloud->header.frame_id.c_str(), error.what());
      return;
    }

    const tf2::Quaternion rotation(
        transform.transform.rotation.x, transform.transform.rotation.y,
        transform.transform.rotation.z, transform.transform.rotation.w);
    const tf2::Vector3 translation(
        transform.transform.translation.x, transform.transform.translation.y,
        transform.transform.translation.z);
    const tf2::Transform sensor_to_world(rotation, translation);
    const tf2::Vector3 sensor_origin = sensor_to_world.getOrigin();
    octomap::Pointcloud pointcloud;
    std::size_t input_points = 0;
    std::size_t accepted_points = 0;
    std::size_t rejected_range_points = 0;

    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*cloud, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        ++input_points;
        const double local_x = *x;
        const double local_y = *y;
        const double local_z = *z;
        if (!std::isfinite(local_x) || !std::isfinite(local_y) ||
            !std::isfinite(local_z)) {
          continue;
        }
        if (std::hypot(local_x, local_y) > max_update_range_) {
          ++rejected_range_points;
          continue;
        }
        const tf2::Vector3 world_point =
            sensor_to_world * tf2::Vector3(local_x, local_y, local_z);
        const double distance =
            std::sqrt(local_x * local_x + local_y * local_y + local_z * local_z);
        if (distance < min_range_ || distance > max_range_) {
          continue;
        }
        pointcloud.push_back(octomap::point3d(
            static_cast<float>(world_point.x()),
            static_cast<float>(world_point.y()),
            static_cast<float>(world_point.z())));
        ++accepted_points;
      }
    } catch (const std::exception &error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "PointCloud2 conversion failed: %s", error.what());
      return;
    }

    if (pointcloud.size() == 0) {
      return;
    }

    std::scoped_lock lock(tree_mutex_);
    tree_->insertPointCloud(pointcloud,
                            octomap::point3d(sensor_origin.x(), sensor_origin.y(),
                                             sensor_origin.z()),
                            max_range_, false, true);
    dirty_ = true;
    ++cloud_count_;
    accepted_point_count_ += accepted_points;
    input_point_count_ += input_points;
    rejected_range_point_count_ += rejected_range_points;
    rejected_range_point_count_last_ = rejected_range_points;
  }

  void publish_map() {
    std::scoped_lock lock(tree_mutex_);
    if (!dirty_) {
      return;
    }
    tree_->updateInnerOccupancy();
    octomap_msgs::msg::Octomap message;
    if (!octomap_msgs::binaryMapToMsg(*tree_, message)) {
      RCLCPP_ERROR(get_logger(), "Failed to serialize OctoMap");
      return;
    }
    message.header.stamp = now();
    message.header.frame_id = world_frame_;
    map_publisher_->publish(message);
    dirty_ = false;
    RCLCPP_INFO(get_logger(),
                "published OctoMap clouds=%zu points=%zu leaves=%zu "
                "last_rejected_range=%zu total_rejected_range=%zu",
                cloud_count_, accepted_point_count_, tree_->size(),
                rejected_range_point_count_last_, rejected_range_point_count_);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string world_frame_;
  double resolution_;
  double min_range_;
  double max_range_;
  double max_update_range_;
  double publish_period_;
  double tf_timeout_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<octomap::OcTree> tree_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr map_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  std::mutex tree_mutex_;
  bool dirty_{false};
  std::size_t cloud_count_{0};
  std::size_t input_point_count_{0};
  std::size_t accepted_point_count_{0};
  std::size_t rejected_range_point_count_{0};
  std::size_t rejected_range_point_count_last_{0};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudOctomapBridge>());
  rclcpp::shutdown();
  return 0;
}
