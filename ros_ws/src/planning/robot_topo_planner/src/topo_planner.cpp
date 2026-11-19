#include "robot_topo_planner/topo_planner.hpp"

#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace robot_topo {

void TopoPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                            std::shared_ptr<tf2_ros::Buffer> tf,
                            std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
    (void)tf;
    node_ = parent;
    const auto node = node_.lock();
    if (!node || !costmap_ros) throw std::invalid_argument("Topo planner requires a lifecycle node and costmap");
    costmap_ros_ = std::move(costmap_ros);
    frame_ = costmap_ros_->getGlobalFrameID();
    const auto get_double = [&](const std::string& key, double default_value) {
        const auto parameter = name + "." + key;
        if (!node->has_parameter(parameter)) node->declare_parameter(parameter, default_value);
        return node->get_parameter(parameter).as_double();
    };
    const auto get_integer = [&](const std::string& key, int default_value) {
        const auto parameter = name + "." + key;
        if (!node->has_parameter(parameter)) node->declare_parameter(parameter, default_value);
        const auto value = node->get_parameter(parameter).as_int();
        if (value < 1 || value > std::numeric_limits<int>::max()) throw std::invalid_argument(parameter);
        return static_cast<int>(value);
    };
    options_.clearance_radius = get_double("clearance_radius", options_.clearance_radius);
    if (!std::isfinite(options_.clearance_radius) || options_.clearance_radius < 0.0)
        throw std::invalid_argument("Invalid clearance radius");
    options_.clearance_radius = std::max(options_.clearance_radius, costmap_ros_->getRobotRadius());
    options_.node_spacing = get_double("node_spacing", options_.node_spacing);
    options_.connector_radius = get_double("connector_radius", options_.connector_radius);
    options_.max_connector_expansions = get_integer("max_connector_expansions", options_.max_connector_expansions);
    options_.max_connections = get_integer("max_connections", options_.max_connections);
    Graph({3, 3, 1.0, 0.0, 0.0}, std::vector<int8_t>(9, 100), options_);
    if (!node->has_parameter(name + ".map_topic")) node->declare_parameter(name + ".map_topic", "/map");
    map_subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        node->get_parameter(name + ".map_topic").as_string(), rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) { receiveMap(std::move(message)); });
}

void TopoPlanner::receiveMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
    const auto node = node_.lock();
    if (!node) return;
    std::lock_guard<std::mutex> lock(graph_mutex_);
    try {
        const auto& origin = message->info.origin;
        const auto& orientation = origin.orientation;
        if (message->header.frame_id != frame_ || !std::isfinite(orientation.x) ||
            !std::isfinite(orientation.y) || !std::isfinite(orientation.z) || !std::isfinite(orientation.w) ||
            std::abs(orientation.x) > 1e-6 || std::abs(orientation.y) > 1e-6 ||
            std::abs(orientation.z) > 1e-6 || std::abs(std::abs(orientation.w) - 1.0) > 1e-6 ||
            message->info.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
            message->info.height > static_cast<uint32_t>(std::numeric_limits<int>::max()))
            throw std::invalid_argument("Map must be axis-aligned in the costmap global frame");
        if (last_map_ && message->info.width == last_map_->info.width && message->info.height == last_map_->info.height &&
            message->info.resolution == last_map_->info.resolution &&
            origin.position.x == last_map_->info.origin.position.x && origin.position.y == last_map_->info.origin.position.y &&
            message->data == last_map_->data) return;
        const Grid grid{static_cast<int>(message->info.width), static_cast<int>(message->info.height),
                        message->info.resolution, origin.position.x, origin.position.y};
        const auto begin = std::chrono::steady_clock::now();
        graph_ = std::make_shared<Graph>(grid, message->data, options_);
        last_map_ = std::move(message);
        const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        RCLCPP_INFO(node->get_logger(), "Topo map: %dx%d cells -> %zu nodes / %zu edges, build %.1f ms",
                    grid.width, grid.height, graph_->nodeCount(), graph_->edgeCount(), elapsed);
    } catch (const std::exception& error) {
        graph_.reset();
        last_map_.reset();
        RCLCPP_ERROR(node->get_logger(), "Topo map rejected: %s", error.what());
    }
}

void TopoPlanner::cleanup() {
    active_ = false;
    map_subscription_.reset();
    std::lock_guard<std::mutex> lock(graph_mutex_);
    graph_.reset();
    last_map_.reset();
}

void TopoPlanner::activate() { active_ = true; }
void TopoPlanner::deactivate() { active_ = false; }

nav_msgs::msg::Path TopoPlanner::createPlan(const geometry_msgs::msg::PoseStamped& start,
                                           const geometry_msgs::msg::PoseStamped& goal) {
    const auto node = node_.lock();
    if (!active_ || !node) throw nav2_core::PlannerException("Topo planner is inactive");
    if (start.header.frame_id != frame_ || goal.header.frame_id != frame_)
        throw nav2_core::PlannerException("Start and goal must use the costmap global frame");
    std::shared_ptr<const Graph> graph;
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        graph = graph_;
    }
    if (!graph) throw nav2_core::PlannerException("No valid topology map received");
    const auto costmap = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
    const Grid live_grid{static_cast<int>(costmap->getSizeInCellsX()), static_cast<int>(costmap->getSizeInCellsY()),
                         costmap->getResolution(), costmap->getOriginX(), costmap->getOriginY()};
    const auto collision_check = [&](Point first, Point second) {
        return segmentFree(live_grid, first, second, [&](int cell_index) {
            return costmap->getCharMap()[cell_index] < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
        });
    };
    const auto begin = std::chrono::steady_clock::now();
    const Route route = graph->plan({start.pose.position.x, start.pose.position.y},
                                     {goal.pose.position.x, goal.pose.position.y}, collision_check);
    const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    RCLCPP_DEBUG(node->get_logger(), "Topo search: %zu graph / %zu connector expansions, %.2f ms",
                 route.graph_expansions, route.connector_expansions, elapsed);
    if (route.points.empty()) throw nav2_core::PlannerException("No collision-free topology route within connector limits");
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_;
    path.header.stamp = node->now();
    const double spacing = std::min(graph->grid().resolution, live_grid.resolution);
    for (std::size_t index = 1; index < route.points.size(); ++index) {
        const auto first = route.points[index - 1], second = route.points[index];
        const int steps = std::max(1, static_cast<int>(std::ceil(distance(first, second) / spacing)));
        const double yaw = std::atan2(second.y - first.y, second.x - first.x);
        for (int step = 0; step < steps; ++step) {
            const double fraction = static_cast<double>(step) / steps;
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = first.x + fraction * (second.x - first.x);
            pose.pose.position.y = first.y + fraction * (second.y - first.y);
            pose.pose.orientation.z = std::sin(yaw / 2.0);
            pose.pose.orientation.w = std::cos(yaw / 2.0);
            path.poses.push_back(pose);
        }
    }
    auto final_pose = goal;
    final_pose.header = path.header;
    path.poses.push_back(final_pose);
    return path;
}

}

PLUGINLIB_EXPORT_CLASS(robot_topo::TopoPlanner, nav2_core::GlobalPlanner)
