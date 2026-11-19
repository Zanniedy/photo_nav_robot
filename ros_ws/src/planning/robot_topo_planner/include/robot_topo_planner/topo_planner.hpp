#pragma once

#include "robot_topo_planner/graph.hpp"

#include <nav2_core/global_planner.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <atomic>
#include <mutex>

namespace robot_topo {

class TopoPlanner : public nav2_core::GlobalPlanner {
public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                   std::shared_ptr<tf2_ros::Buffer> tf,
                   std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
    void cleanup() override;
    void activate() override;
    void deactivate() override;
    nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                  const geometry_msgs::msg::PoseStamped& goal) override;

private:
    void receiveMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message);
    rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr last_map_;
    std::shared_ptr<const Graph> graph_;
    Options options_;
    std::string frame_;
    std::mutex graph_mutex_;
    std::atomic<bool> active_{false};
};

}
