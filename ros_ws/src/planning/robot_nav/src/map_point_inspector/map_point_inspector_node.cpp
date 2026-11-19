#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace map_point_inspector {

class MapPointInspector final : public rclcpp::Node {
public:
  MapPointInspector()
  : Node("map_point_inspector") {
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/mapUGV", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        map_ = *message;
        report_path_locked();
      });

    uav_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/mapUAV", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        uav_map_ = *message;
        report_path_locked();
      });

    point_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/clicked_point", rclcpp::QoS(10),
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr message) {
        inspect_point(*message);
      });

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/zhao_lio/path", rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        path_ = *message;
        report_path_locked();
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/zhao_lio/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        geometry_msgs::msg::PoseStamped pose;
        pose.header = message->header;
        pose.pose = message->pose.pose;
        if (!odom_frame_.empty() && odom_frame_ != pose.header.frame_id) {
          odom_path_.clear();
        }
        odom_frame_ = pose.header.frame_id;
        odom_path_.push_back(pose);
        if (odom_path_.size() > 30000) odom_path_.erase(odom_path_.begin(), odom_path_.begin() + 10000);
        nav_msgs::msg::Path path;
        path.header = message->header;
        path.poses = odom_path_;
        odom_path_pub_->publish(path);
        report_path_locked();
      });

    odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("/zhao_lio/odom_path", 10);

    RCLCPP_INFO(get_logger(),
      "Listening: /clicked_point, /mapUGV, /zhao_lio/path, /zhao_lio/odom");
  }

private:
  static const char *status(int8_t value) {
    if (value < 0) return "unknown";
    if (value >= 50) return "occupied";
    return "free";
  }

  bool cell_locked(double x, double y, int & column, int & row, int8_t & value) const {
    if (!map_ || map_->info.resolution <= 0.0 || map_->info.width == 0 || map_->info.height == 0) {
      return false;
    }
    column = static_cast<int>(std::floor((x - map_->info.origin.position.x) / map_->info.resolution));
    row = static_cast<int>(std::floor((y - map_->info.origin.position.y) / map_->info.resolution));
    if (column < 0 || row < 0 || column >= static_cast<int>(map_->info.width) ||
        row >= static_cast<int>(map_->info.height)) {
      return false;
    }
    const std::size_t index = static_cast<std::size_t>(row) * map_->info.width + column;
    if (index >= map_->data.size()) return false;
    value = map_->data[index];
    return true;
  }

  void inspect_point(const geometry_msgs::msg::PointStamped & point) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_) {
      RCLCPP_WARN(get_logger(), "clicked point received before /mapUGV");
      return;
    }
    if (!point.header.frame_id.empty() && point.header.frame_id != map_->header.frame_id) {
      RCLCPP_WARN(get_logger(), "clicked frame=%s but map frame=%s; refusing implicit transform",
        point.header.frame_id.c_str(), map_->header.frame_id.c_str());
      return;
    }

    int column = 0;
    int row = 0;
    int8_t value = -1;
    if (!cell_locked(point.point.x, point.point.y, column, row, value)) {
      RCLCPP_INFO(get_logger(), "clicked (%.3f, %.3f) is outside /mapUGV", point.point.x, point.point.y);
      return;
    }

    double nearest_distance = std::numeric_limits<double>::infinity();
    int8_t nearest_value = -1;
    const auto & trajectory = odom_path_.empty() ? path_.poses : odom_path_;
    const auto & trajectory_frame = odom_path_.empty() ? path_.header.frame_id : odom_frame_;
    for (const auto & pose : trajectory) {
      if (!trajectory_frame.empty() && trajectory_frame != map_->header.frame_id) continue;
      const double dx = pose.pose.position.x - point.point.x;
      const double dy = pose.pose.position.y - point.point.y;
      const double distance = std::hypot(dx, dy);
      if (distance >= nearest_distance) continue;
      int path_column = 0;
      int path_row = 0;
      int8_t path_value = -1;
      if (cell_locked(pose.pose.position.x, pose.pose.position.y, path_column, path_row, path_value)) {
        nearest_distance = distance;
        nearest_value = path_value;
      }
    }

    if (std::isfinite(nearest_distance)) {
      RCLCPP_INFO(get_logger(),
        "CLICK x=%.3f y=%.3f cell=(%d,%d) value=%d status=%s; nearest_odom=%.3fm status=%s",
        point.point.x, point.point.y, column, row, static_cast<int>(value), status(value),
        nearest_distance, status(nearest_value));
    } else {
      RCLCPP_INFO(get_logger(),
        "CLICK x=%.3f y=%.3f cell=(%d,%d) value=%d status=%s; no matching odom path",
        point.point.x, point.point.y, column, row, static_cast<int>(value), status(value));
    }
  }

  void report_path_locked() {
    if (!map_ || (path_.poses.empty() && odom_path_.empty())) return;
    const auto & trajectory = odom_path_.empty() ? path_.poses : odom_path_;
    const auto & trajectory_frame = odom_path_.empty() ? path_.header.frame_id : odom_frame_;
    if (!trajectory_frame.empty() && trajectory_frame != map_->header.frame_id) return;

    std::size_t free = 0;
    std::size_t occupied = 0;
    std::size_t unknown = 0;
    std::size_t outside = 0;
    for (const auto & pose : trajectory) {
      int column = 0;
      int row = 0;
      int8_t value = -1;
      if (!cell_locked(pose.pose.position.x, pose.pose.position.y, column, row, value)) {
        ++outside;
      } else if (value < 0) {
        ++unknown;
      } else if (value >= 50) {
        ++occupied;
      } else {
        ++free;
      }
    }

    const std::size_t total = free + occupied + unknown;
    const bool map_changed = map_->data.size() != last_map_size_;
    const bool path_changed = trajectory.size() >= last_path_size_ + 100 || trajectory.size() < last_path_size_;
    if (!map_changed && !path_changed) return;
    last_path_size_ = trajectory.size();
    last_map_size_ = map_->data.size();
    RCLCPP_INFO(get_logger(),
      "ODOM_PATH poses=%zu frame=%s map=%ux%u free=%zu occupied=%zu unknown=%zu outside=%zu occupied_ratio=%.3f",
      trajectory.size(), trajectory_frame.c_str(), map_->info.width, map_->info.height,
      free, occupied, unknown, outside, total == 0 ? 0.0 : static_cast<double>(occupied) / total);

    if (uav_map_ && uav_map_->info.width != 0 && uav_map_->info.height != 0 &&
      uav_map_->header.frame_id == map_->header.frame_id) {
      std::size_t uav_free = 0;
      std::size_t uav_occupied = 0;
      std::size_t uav_unknown = 0;
      std::size_t uav_outside = 0;
      for (const auto & pose : trajectory) {
        int column = 0;
        int row = 0;
        int8_t value = -1;
        if (!cell_locked_in_map(*uav_map_, pose.pose.position.x, pose.pose.position.y,
          column, row, value)) {
          ++uav_outside;
        } else if (value < 0) {
          ++uav_unknown;
        } else if (value >= 50) {
          ++uav_occupied;
        } else {
          ++uav_free;
        }
      }
      const std::size_t uav_total = uav_free + uav_occupied + uav_unknown;
      RCLCPP_INFO(get_logger(),
        "ODOM_PATH_UAV poses=%zu map=%ux%u free=%zu occupied=%zu unknown=%zu outside=%zu occupied_ratio=%.3f",
        trajectory.size(), uav_map_->info.width, uav_map_->info.height,
        uav_free, uav_occupied, uav_unknown, uav_outside,
        uav_total == 0 ? 0.0 : static_cast<double>(uav_occupied) / uav_total);
    }
  }

  static bool cell_locked_in_map(const nav_msgs::msg::OccupancyGrid & map,
    double x, double y, int & column, int & row, int8_t & value) {
    if (map.info.resolution <= 0.0 || map.info.width == 0 || map.info.height == 0) {
      return false;
    }
    column = static_cast<int>(std::floor((x - map.info.origin.position.x) / map.info.resolution));
    row = static_cast<int>(std::floor((y - map.info.origin.position.y) / map.info.resolution));
    if (column < 0 || row < 0 || column >= static_cast<int>(map.info.width) ||
      row >= static_cast<int>(map.info.height)) {
      return false;
    }
    const std::size_t index = static_cast<std::size_t>(row) * map.info.width + column;
    if (index >= map.data.size()) return false;
    value = map.data[index];
    return true;
  }

  std::mutex mutex_;
  std::optional<nav_msgs::msg::OccupancyGrid> map_;
  std::optional<nav_msgs::msg::OccupancyGrid> uav_map_;
  nav_msgs::msg::Path path_;
  std::vector<geometry_msgs::msg::PoseStamped> odom_path_;
  std::string odom_frame_;
  std::size_t last_path_size_{0};
  std::size_t last_map_size_{0};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr uav_map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr point_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
};

}  // namespace map_point_inspector

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_point_inspector::MapPointInspector>());
  rclcpp::shutdown();
  return 0;
}
