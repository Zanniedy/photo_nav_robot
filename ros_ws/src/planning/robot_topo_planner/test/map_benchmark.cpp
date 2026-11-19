#include "robot_topo_planner/graph.hpp"

#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <cstdio>
#include <queue>
#include <random>
#include <stdexcept>

namespace {

struct ReferenceResult { bool reachable = false; std::size_t expansions = 0; };

ReferenceResult gridAstar(const robot_topo::Graph& graph, int start, int goal) {
    const auto& grid = graph.grid();
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> costs(static_cast<std::size_t>(grid.width) * grid.height, infinity);
    std::vector<bool> closed(costs.size(), false);
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    costs[start] = 0.0;
    queue.emplace(robot_topo::distance(grid.center(start), grid.center(goal)), start);
    ReferenceResult result;
    while (!queue.empty()) {
        const int current = queue.top().second;
        queue.pop();
        if (closed[current]) continue;
        closed[current] = true;
        ++result.expansions;
        if (current == goal) {
            result.reachable = true;
            return result;
        }
        const int row = current / grid.width, column = current % grid.width;
        for (int row_delta = -1; row_delta <= 1; ++row_delta)
            for (int column_delta = -1; column_delta <= 1; ++column_delta) {
                if (row_delta == 0 && column_delta == 0) continue;
                const int next_row = row + row_delta, next_column = column + column_delta;
                if (next_row < 0 || next_row >= grid.height || next_column < 0 || next_column >= grid.width) continue;
                const int next = next_row * grid.width + next_column;
                if (closed[next] || !graph.lineFree(grid.center(current), grid.center(next))) continue;
                const double cost = costs[current] + robot_topo::distance(grid.center(current), grid.center(next));
                if (cost >= costs[next]) continue;
                costs[next] = cost;
                queue.emplace(cost + robot_topo::distance(grid.center(next), grid.center(goal)), next);
            }
    }
    return result;
}

}

int main(int argc, char** argv) {
    try {
        if (argc != 5 && argc != 6) {
            std::fprintf(stderr, "Usage: topo_map_benchmark image resolution origin_x origin_y [trials]\n");
            return 2;
        }
        cv::setNumThreads(1);
        const cv::Mat image = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
        if (image.empty()) throw std::runtime_error("Cannot load map image");
        const robot_topo::Grid grid{image.cols, image.rows, std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4])};
        const int trials = argc == 6 ? std::stoi(argv[5]) : 100;
        if (trials < 1) throw std::invalid_argument("Trials must be positive");
        std::vector<int8_t> occupancy(static_cast<std::size_t>(grid.width) * grid.height);
        for (int row = 0; row < grid.height; ++row)
            for (int column = 0; column < grid.width; ++column) {
                const double occupied = (255 - image.at<uint8_t>(grid.height - 1 - row, column)) / 255.0;
                occupancy[row * grid.width + column] = occupied > 0.65 ? 100 : (occupied < 0.25 ? 0 : -1);
            }
        const auto before_build = std::chrono::steady_clock::now();
        robot_topo::Graph graph(grid, occupancy);
        const double build_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before_build).count();
        std::vector<int> free_cells;
        for (int cell_index = 0; cell_index < static_cast<int>(occupancy.size()); ++cell_index)
            if (graph.free(grid.center(cell_index))) free_cells.push_back(cell_index);
        if (free_cells.empty()) throw std::runtime_error("No free space after footprint inflation");
        std::mt19937 generator(7);
        std::uniform_int_distribution<std::size_t> select(0, free_cells.size() - 1);
        int reference_reachable = 0, topo_reachable = 0, missed = 0;
        std::size_t grid_expansions = 0, graph_expansions = 0, connector_expansions = 0;
        double topo_ms = 0.0, grid_ms = 0.0;
        for (int trial = 0; trial < trials; ++trial) {
            const int start = free_cells[select(generator)], goal = free_cells[select(generator)];
            auto before = std::chrono::steady_clock::now();
            const auto route = graph.plan(grid.center(start), grid.center(goal));
            topo_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count();
            before = std::chrono::steady_clock::now();
            const auto reference = gridAstar(graph, start, goal);
            grid_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count();
            reference_reachable += reference.reachable;
            topo_reachable += !route.points.empty();
            missed += reference.reachable && route.points.empty();
            grid_expansions += reference.expansions;
            graph_expansions += route.graph_expansions;
            connector_expansions += route.connector_expansions;
            if (!route.points.empty() && !reference.reachable) throw std::runtime_error("Reachability mismatch");
            for (std::size_t index = 1; index < route.points.size(); ++index)
                if (!graph.lineFree(route.points[index - 1], route.points[index])) throw std::runtime_error("Unsafe path segment");
        }
        std::printf("cells=%zu free=%zu nodes=%zu edges=%zu build_ms=%.3f\n", occupancy.size(), free_cells.size(),
                    graph.nodeCount(), graph.edgeCount(), build_ms);
        std::printf("trials=%d reference_reachable=%d topo_reachable=%d missed=%d\n",
                    trials, reference_reachable, topo_reachable, missed);
        std::printf("mean_expansions grid_astar=%.1f topo_graph=%.1f topo_connectors=%.1f\n",
                    static_cast<double>(grid_expansions) / trials, static_cast<double>(graph_expansions) / trials,
                    static_cast<double>(connector_expansions) / trials);
        std::printf("mean_ms grid_astar=%.3f topo=%.3f\n", grid_ms / trials, topo_ms / trials);
        return missed == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 2;
    }
}
