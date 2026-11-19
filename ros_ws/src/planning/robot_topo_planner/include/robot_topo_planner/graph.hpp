#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace robot_topo {

struct Point {
    double x = 0.0, y = 0.0;
};

inline double distance(Point first, Point second) {
    return std::hypot(first.x - second.x, first.y - second.y);
}

struct Grid {
    int width = 0, height = 0;
    double resolution = 0.05, origin_x = 0.0, origin_y = 0.0;
    int cell(Point point) const;
    Point center(int cell) const;
};

template<class IsFree>
bool segmentFree(const Grid& grid, Point start, Point goal, IsFree is_free) {
    const int start_cell = grid.cell(start), goal_cell = grid.cell(goal);
    if (start_cell < 0 || goal_cell < 0 || !is_free(start_cell) || !is_free(goal_cell)) return false;
    int column = start_cell % grid.width, row = start_cell / grid.width;
    const int goal_column = goal_cell % grid.width, goal_row = goal_cell / grid.width;
    const double start_x = (start.x - grid.origin_x) / grid.resolution;
    const double start_y = (start.y - grid.origin_y) / grid.resolution;
    const double delta_x = (goal.x - start.x) / grid.resolution;
    const double delta_y = (goal.y - start.y) / grid.resolution;
    const int step_x = delta_x > 0.0 ? 1 : -1, step_y = delta_y > 0.0 ? 1 : -1;
    const double infinity = std::numeric_limits<double>::infinity();
    const double stride_x = delta_x == 0.0 ? infinity : 1.0 / std::abs(delta_x);
    const double stride_y = delta_y == 0.0 ? infinity : 1.0 / std::abs(delta_y);
    double next_x = delta_x == 0.0 ? infinity : (column + (step_x > 0 ? 1 : 0) - start_x) / delta_x;
    double next_y = delta_y == 0.0 ? infinity : (row + (step_y > 0 ? 1 : 0) - start_y) / delta_y;
    const auto clear = [&](int candidate_column, int candidate_row) {
        return candidate_column >= 0 && candidate_column < grid.width && candidate_row >= 0 &&
               candidate_row < grid.height && is_free(candidate_row * grid.width + candidate_column);
    };
    while (column != goal_column || row != goal_row) {
        if (std::abs(next_x - next_y) < 1e-12) {
            if (!clear(column + step_x, row) || !clear(column, row + step_y)) return false;
            column += step_x;
            row += step_y;
            next_x += stride_x;
            next_y += stride_y;
        } else if (next_x < next_y) {
            column += step_x;
            next_x += stride_x;
        } else {
            row += step_y;
            next_y += stride_y;
        }
        if (!clear(column, row)) return false;
    }
    return true;
}

struct Options {
    double clearance_radius = 0.28;
    double node_spacing = 0.5;
    double connector_radius = 3.0;
    int max_connector_expansions = 20000;
    int max_connections = 8;
};

struct Route {
    std::vector<Point> points;
    std::size_t graph_expansions = 0, connector_expansions = 0;
};

class Graph {
public:
    using CollisionCheck = std::function<bool(Point, Point)>;
    Graph(Grid grid, const std::vector<int8_t>& occupancy, Options options = {});
    Route plan(Point start, Point goal, const CollisionCheck& collision_check = {}) const;
    bool free(Point point) const;
    bool lineFree(Point start, Point goal, const CollisionCheck& collision_check = {}) const;
    std::size_t nodeCount() const { return nodes_.size(); }
    std::size_t edgeCount() const;
    const Grid& grid() const { return grid_; }

private:
    struct Edge { int target; double length; std::vector<Point> points; };
    struct Node { int cell; std::vector<Edge> edges; };
    struct Connection { int node; double length; std::vector<Point> points; };
    std::vector<Connection> connect(Point point, const CollisionCheck& collision_check,
                                    std::size_t& expansions) const;
    void build(const std::vector<int8_t>& occupancy);
    Grid grid_;
    Options options_;
    std::vector<uint8_t> free_;
    std::vector<int> node_at_;
    std::vector<Node> nodes_;
};

}
