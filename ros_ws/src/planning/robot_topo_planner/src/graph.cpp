#include "robot_topo_planner/graph.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace robot_topo {
namespace {

cv::Mat thin(cv::Mat mask) {
    bool changed = true;
    while (changed) {
        changed = false;
        for (int pass = 0; pass < 2; ++pass) {
            std::vector<cv::Point> removed;
            for (int row = 1; row + 1 < mask.rows; ++row) {
                for (int column = 1; column + 1 < mask.cols; ++column) {
                    if (!mask.at<uint8_t>(row, column)) continue;
                    const std::array<int, 8> adjacent = {
                        mask.at<uint8_t>(row - 1, column), mask.at<uint8_t>(row - 1, column + 1),
                        mask.at<uint8_t>(row, column + 1), mask.at<uint8_t>(row + 1, column + 1),
                        mask.at<uint8_t>(row + 1, column), mask.at<uint8_t>(row + 1, column - 1),
                        mask.at<uint8_t>(row, column - 1), mask.at<uint8_t>(row - 1, column - 1)};
                    int count = 0, transitions = 0;
                    for (int index = 0; index < 8; ++index) {
                        count += adjacent[index];
                        transitions += adjacent[index] == 0 && adjacent[(index + 1) % 8] != 0;
                    }
                    if (count < 2 || count > 6 || transitions != 1) continue;
                    const bool removable = pass == 0
                        ? !(adjacent[0] && adjacent[2] && adjacent[4]) && !(adjacent[2] && adjacent[4] && adjacent[6])
                        : !(adjacent[0] && adjacent[2] && adjacent[6]) && !(adjacent[0] && adjacent[4] && adjacent[6]);
                    if (removable) removed.emplace_back(column, row);
                }
            }
            for (const auto& point : removed) mask.at<uint8_t>(point) = 0;
            changed = changed || !removed.empty();
        }
    }
    return mask;
}

void append(std::vector<Point>& destination, const std::vector<Point>& source) {
    for (const auto& point : source)
        if (destination.empty() || distance(destination.back(), point) > 1e-10) destination.push_back(point);
}

uint64_t edgeKey(int first, int second) {
    return (static_cast<uint64_t>(std::min(first, second)) << 32) | static_cast<uint32_t>(std::max(first, second));
}

}

int Grid::cell(Point point) const {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || resolution <= 0.0) return -1;
    const double column = std::floor((point.x - origin_x) / resolution);
    const double row = std::floor((point.y - origin_y) / resolution);
    if (column < 0 || column >= width || row < 0 || row >= height) return -1;
    return static_cast<int>(row) * width + static_cast<int>(column);
}

Point Grid::center(int cell_index) const {
    return {origin_x + (cell_index % width + 0.5) * resolution,
            origin_y + (cell_index / width + 0.5) * resolution};
}

Graph::Graph(Grid grid, const std::vector<int8_t>& occupancy, Options options)
    : grid_(grid), options_(options) {
    if (grid.width < 3 || grid.height < 3 || !std::isfinite(grid.resolution) || grid.resolution <= 0.0 ||
        !std::isfinite(grid.origin_x) || !std::isfinite(grid.origin_y) ||
        static_cast<int64_t>(grid.width) * grid.height > std::numeric_limits<int>::max() ||
        occupancy.size() != static_cast<std::size_t>(grid.width) * grid.height)
        throw std::invalid_argument("Invalid occupancy grid geometry or data size");
    if (!std::isfinite(options.clearance_radius) || options.clearance_radius < 0.0 ||
        !std::isfinite(options.node_spacing) || options.node_spacing <= 0.0 ||
        !std::isfinite(options.connector_radius) || options.connector_radius <= 0.0 ||
        options.max_connector_expansions < 1 || options.max_connections < 1 || options.max_connections > 64)
        throw std::invalid_argument("Invalid topology planner options");
    build(occupancy);
}

bool Graph::free(Point point) const {
    const int cell_index = grid_.cell(point);
    return cell_index >= 0 && free_[cell_index];
}

bool Graph::lineFree(Point start, Point goal, const CollisionCheck& collision_check) const {
    return segmentFree(grid_, start, goal, [&](int cell_index) { return free_[cell_index] != 0; }) &&
           (!collision_check || collision_check(start, goal));
}

std::size_t Graph::edgeCount() const {
    std::size_t count = 0;
    for (const auto& node : nodes_) count += node.edges.size();
    return count / 2;
}

void Graph::build(const std::vector<int8_t>& occupancy) {
    cv::Mat mask(grid_.height + 2, grid_.width + 2, CV_8U, cv::Scalar(0));
    for (int row = 0; row < grid_.height; ++row)
        for (int column = 0; column < grid_.width; ++column) {
            const int value = occupancy[row * grid_.width + column];
            mask.at<uint8_t>(row + 1, column + 1) = value >= 0 && value < 50 ? 1 : 0;
        }
    cv::Mat clearance;
    cv::distanceTransform(mask, clearance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    free_.resize(occupancy.size());
    node_at_.assign(occupancy.size(), -1);
    const double minimum = options_.clearance_radius / grid_.resolution + std::sqrt(0.5);
    for (int row = 0; row < grid_.height; ++row)
        for (int column = 0; column < grid_.width; ++column) {
            const bool usable = clearance.at<float>(row + 1, column + 1) > minimum;
            mask.at<uint8_t>(row + 1, column + 1) = usable ? 1 : 0;
            free_[row * grid_.width + column] = usable ? 1 : 0;
        }
    const cv::Mat skeleton = thin(mask)(cv::Rect(1, 1, grid_.width, grid_.height)).clone();
    const auto neighbors = [&](int cell_index) {
        std::vector<int> result;
        const int row = cell_index / grid_.width, column = cell_index % grid_.width;
        for (int row_delta = -1; row_delta <= 1; ++row_delta)
            for (int column_delta = -1; column_delta <= 1; ++column_delta) {
                if (row_delta == 0 && column_delta == 0) continue;
                const int next_row = row + row_delta, next_column = column + column_delta;
                if (next_row < 0 || next_row >= grid_.height || next_column < 0 || next_column >= grid_.width ||
                    !skeleton.at<uint8_t>(next_row, next_column)) continue;
                if (row_delta && column_delta &&
                    (skeleton.at<uint8_t>(row, next_column) || skeleton.at<uint8_t>(next_row, column))) continue;
                const int next = next_row * grid_.width + next_column;
                if (lineFree(grid_.center(cell_index), grid_.center(next))) result.push_back(next);
            }
        return result;
    };
    const auto add_node = [&](int cell_index) {
        if (node_at_[cell_index] < 0) {
            node_at_[cell_index] = static_cast<int>(nodes_.size());
            nodes_.push_back({cell_index, {}});
        }
        return node_at_[cell_index];
    };
    for (int cell_index = 0; cell_index < static_cast<int>(free_.size()); ++cell_index)
        if (skeleton.at<uint8_t>(cell_index / grid_.width, cell_index % grid_.width) &&
            neighbors(cell_index).size() != 2) add_node(cell_index);
    std::unordered_set<uint64_t> visited;
    std::size_t pending = 0;
    const auto process_nodes = [&] {
        while (pending < nodes_.size()) {
            const int source = static_cast<int>(pending++), source_cell = nodes_[source].cell;
            for (const int neighbor : neighbors(source_cell)) {
                if (visited.count(edgeKey(source_cell, neighbor))) continue;
                int previous = source_cell, current = neighbor;
                std::vector<Point> points{grid_.center(source_cell)};
                double length = 0.0;
                while (true) {
                    visited.insert(edgeKey(previous, current));
                    length += distance(grid_.center(previous), grid_.center(current));
                    points.push_back(grid_.center(current));
                    const auto adjacent = neighbors(current);
                    if (node_at_[current] >= 0 || length >= options_.node_spacing || adjacent.size() != 2) break;
                    const int next = adjacent[0] == previous ? adjacent[1] : adjacent[0];
                    if (visited.count(edgeKey(current, next))) break;
                    previous = current;
                    current = next;
                }
                const int target = add_node(current);
                if (target == source) continue;
                nodes_[source].edges.push_back({target, length, points});
                std::reverse(points.begin(), points.end());
                nodes_[target].edges.push_back({source, length, std::move(points)});
            }
        }
    };
    process_nodes();
    for (int cell_index = 0; cell_index < static_cast<int>(free_.size()); ++cell_index) {
        if (!skeleton.at<uint8_t>(cell_index / grid_.width, cell_index % grid_.width)) continue;
        for (const int neighbor : neighbors(cell_index))
            if (!visited.count(edgeKey(cell_index, neighbor))) {
                add_node(cell_index);
                process_nodes();
                break;
            }
    }
}

std::vector<Graph::Connection> Graph::connect(Point point, const CollisionCheck& collision_check,
                                             std::size_t& expansions) const {
    std::vector<Connection> connections;
    const int start = grid_.cell(point);
    if (start < 0 || !lineFree(point, grid_.center(start), collision_check)) return connections;
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::unordered_map<int, double> costs{{start, distance(point, grid_.center(start))}};
    std::unordered_map<int, int> parents{{start, -1}};
    queue.emplace(costs[start], start);
    int expanded = 0;
    while (!queue.empty() && expanded < options_.max_connector_expansions) {
        const auto [cost, current] = queue.top();
        queue.pop();
        if (cost > costs.at(current)) continue;
        ++expanded;
        ++expansions;
        if (node_at_[current] >= 0) {
            std::vector<Point> path;
            for (int cell_index = current; cell_index >= 0; cell_index = parents.at(cell_index))
                path.push_back(grid_.center(cell_index));
            path.push_back(point);
            std::reverse(path.begin(), path.end());
            connections.push_back({node_at_[current], cost, std::move(path)});
            if (static_cast<int>(connections.size()) >= options_.max_connections) break;
        }
        const int row = current / grid_.width, column = current % grid_.width;
        for (int row_delta = -1; row_delta <= 1; ++row_delta)
            for (int column_delta = -1; column_delta <= 1; ++column_delta) {
                if (row_delta == 0 && column_delta == 0) continue;
                const int next_row = row + row_delta, next_column = column + column_delta;
                if (next_row < 0 || next_row >= grid_.height || next_column < 0 || next_column >= grid_.width) continue;
                const int next = next_row * grid_.width + next_column;
                const Point next_point = grid_.center(next);
                if (!free_[next] || distance(point, next_point) > options_.connector_radius ||
                    !lineFree(grid_.center(current), next_point, collision_check)) continue;
                const double next_cost = cost + distance(grid_.center(current), next_point);
                const auto found = costs.find(next);
                if (found != costs.end() && found->second <= next_cost) continue;
                costs[next] = next_cost;
                parents[next] = current;
                queue.emplace(next_cost, next);
            }
    }
    return connections;
}

Route Graph::plan(Point start, Point goal, const CollisionCheck& collision_check) const {
    Route route;
    if (!free(start) || !free(goal)) return route;
    if (lineFree(start, goal, collision_check)) {
        route.points = {start, goal};
        return route;
    }
    const auto starts = connect(start, collision_check, route.connector_expansions);
    const auto goals = connect(goal, collision_check, route.connector_expansions);
    if (starts.empty() || goals.empty()) return route;
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> costs(nodes_.size(), infinity);
    std::vector<int> parents(nodes_.size(), -1), parent_edges(nodes_.size(), -1), roots(nodes_.size(), -1);
    std::unordered_map<int, int> goal_at;
    for (std::size_t index = 0; index < goals.size(); ++index) goal_at[goals[index].node] = static_cast<int>(index);
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    for (std::size_t index = 0; index < starts.size(); ++index) {
        const auto& connection = starts[index];
        costs[connection.node] = connection.length;
        roots[connection.node] = static_cast<int>(index);
        queue.emplace(connection.length + distance(grid_.center(nodes_[connection.node].cell), goal), connection.node);
    }
    double best_cost = infinity;
    int finish = -1, goal_connection = -1;
    while (!queue.empty()) {
        const auto [estimate, current] = queue.top();
        queue.pop();
        if (estimate >= best_cost) break;
        if (estimate > costs[current] + distance(grid_.center(nodes_[current].cell), goal) + 1e-9) continue;
        ++route.graph_expansions;
        const auto found_goal = goal_at.find(current);
        if (found_goal != goal_at.end() && costs[current] + goals[found_goal->second].length < best_cost) {
            finish = current;
            goal_connection = found_goal->second;
            best_cost = costs[current] + goals[goal_connection].length;
        }
        for (std::size_t edge_index = 0; edge_index < nodes_[current].edges.size(); ++edge_index) {
            const auto& edge = nodes_[current].edges[edge_index];
            const double next_cost = costs[current] + edge.length;
            if (next_cost >= costs[edge.target]) continue;
            bool usable = true;
            for (std::size_t point_index = 1; point_index < edge.points.size() && usable; ++point_index)
                usable = lineFree(edge.points[point_index - 1], edge.points[point_index], collision_check);
            if (!usable) continue;
            costs[edge.target] = next_cost;
            parents[edge.target] = current;
            parent_edges[edge.target] = static_cast<int>(edge_index);
            roots[edge.target] = roots[current];
            queue.emplace(next_cost + distance(grid_.center(nodes_[edge.target].cell), goal), edge.target);
        }
    }
    if (finish < 0) return route;
    append(route.points, starts[roots[finish]].points);
    std::vector<std::pair<int, int>> traversed;
    for (int current = finish; parents[current] >= 0; current = parents[current])
        traversed.emplace_back(parents[current], parent_edges[current]);
    for (auto iterator = traversed.rbegin(); iterator != traversed.rend(); ++iterator)
        append(route.points, nodes_[iterator->first].edges[iterator->second].points);
    auto final_connection = goals[goal_connection].points;
    std::reverse(final_connection.begin(), final_connection.end());
    append(route.points, final_connection);
    return route;
}

}
