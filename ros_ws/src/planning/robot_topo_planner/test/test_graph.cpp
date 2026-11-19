#include <gtest/gtest.h>

#include "robot_topo_planner/graph.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace {

struct Map {
    robot_topo::Grid grid{120, 100, 0.1, -1.0, -2.0};
    std::vector<int8_t> cells = std::vector<int8_t>(12000, 0);
    robot_topo::Options options;
    Map() {
        options.clearance_radius = 0.2;
        options.connector_radius = 4.0;
        rectangle(0, 0, 120, 1);
        rectangle(0, 99, 120, 100);
        rectangle(0, 0, 1, 100);
        rectangle(119, 0, 120, 100);
    }
    void rectangle(int left, int top, int right, int bottom, int8_t value = 100) {
        for (int row = top; row < bottom; ++row)
            for (int column = left; column < right; ++column) cells[row * grid.width + column] = value;
    }
    robot_topo::Point point(int column, int row) const { return grid.center(row * grid.width + column); }
};

void expectValid(const robot_topo::Graph& graph, const robot_topo::Route& route,
                 robot_topo::Point start, robot_topo::Point goal,
                 const robot_topo::Graph::CollisionCheck& check = {}) {
    ASSERT_GE(route.points.size(), 2u);
    EXPECT_LT(robot_topo::distance(route.points.front(), start), 1e-9);
    EXPECT_LT(robot_topo::distance(route.points.back(), goal), 1e-9);
    for (std::size_t index = 1; index < route.points.size(); ++index)
        ASSERT_TRUE(graph.lineFree(route.points[index - 1], route.points[index], check));
}

}

TEST(TopoGraph, StraightRouteNeedsNoGraphSearch) {
    Map map;
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    const auto start = map.point(10, 50), goal = map.point(100, 50);
    const auto route = graph.plan(start, goal);
    expectValid(graph, route, start, goal);
    EXPECT_EQ(route.graph_expansions, 0u);
    EXPECT_EQ(route.connector_expansions, 0u);
    EXPECT_LT(graph.nodeCount(), map.cells.size() / 50);
}

TEST(TopoGraph, SearchesCompressedSkeletonAroundObstacle) {
    Map map;
    map.rectangle(45, 30, 75, 70);
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    const auto start = map.point(20, 50), goal = map.point(100, 50);
    const auto route = graph.plan(start, goal);
    expectValid(graph, route, start, goal);
    EXPECT_GT(route.graph_expansions, 0u);
    EXPECT_LT(graph.nodeCount(), map.cells.size() / 30);
    EXPECT_LE(route.graph_expansions, graph.nodeCount());
    EXPECT_GT(graph.edgeCount(), 0u);
}

TEST(TopoGraph, RechecksDynamicObstaclesAndRecoversWithoutRebuilding) {
    Map map;
    map.rectangle(45, 30, 75, 70);
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    const auto start = map.point(20, 50), goal = map.point(100, 50);
    const auto node_count = graph.nodeCount();
    std::vector<uint8_t> live(map.cells.size(), 1);
    const auto check = [&](robot_topo::Point first, robot_topo::Point second) {
        return robot_topo::segmentFree(map.grid, first, second, [&](int cell_index) { return live[cell_index] != 0; });
    };
    for (int row = 0; row < 30; ++row)
        for (int column = 55; column <= 65; ++column) live[row * map.grid.width + column] = 0;
    const auto detour = graph.plan(start, goal, check);
    expectValid(graph, detour, start, goal, check);
    EXPECT_TRUE(std::any_of(detour.points.begin(), detour.points.end(), [&](robot_topo::Point point) {
        return point.y > map.point(60, 70).y;
    }));
    for (int row = 70; row < map.grid.height; ++row)
        for (int column = 55; column <= 65; ++column) live[row * map.grid.width + column] = 0;
    EXPECT_TRUE(graph.plan(start, goal, check).points.empty());
    std::fill(live.begin(), live.end(), 1);
    expectValid(graph, graph.plan(start, goal, check), start, goal, check);
    EXPECT_EQ(graph.nodeCount(), node_count);
}

TEST(TopoGraph, RejectsUnknownDisconnectedAndOccupiedGoals) {
    Map map;
    map.rectangle(58, 0, 62, 100, -1);
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    EXPECT_TRUE(graph.plan(map.point(20, 50), map.point(100, 50)).points.empty());
    EXPECT_TRUE(graph.plan(map.point(20, 50), map.point(60, 50)).points.empty());
    EXPECT_TRUE(graph.plan(map.point(20, 50), map.point(0, 50)).points.empty());
    EXPECT_TRUE(graph.plan(map.point(20, 50), {-100.0, 0.0}).points.empty());
    EXPECT_TRUE(graph.plan({std::numeric_limits<double>::quiet_NaN(), 0.0}, map.point(20, 50)).points.empty());
}

TEST(TopoGraph, FootprintCannotPassNarrowDoor) {
    Map map;
    map.rectangle(58, 0, 62, 100);
    map.rectangle(58, 49, 62, 52, 0);
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    EXPECT_TRUE(graph.plan(map.point(20, 50), map.point(100, 50)).points.empty());
}

TEST(TopoGraph, BoundedConnectorsFailClosed) {
    Map map;
    map.rectangle(45, 30, 75, 70);
    map.options.max_connector_expansions = 1;
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    const auto route = graph.plan(map.point(10, 50), map.point(110, 50));
    EXPECT_TRUE(route.points.empty());
    EXPECT_LE(route.connector_expansions, 2u);
}

TEST(TopoGraph, SupercoverRejectsDiagonalCornerCutting) {
    const robot_topo::Grid grid{3, 3, 1.0, 0.0, 0.0};
    const auto free = [](int cell_index) { return cell_index != 1; };
    EXPECT_FALSE(robot_topo::segmentFree(grid, grid.center(0), grid.center(4), free));
    EXPECT_FALSE(robot_topo::segmentFree(grid, grid.center(4), grid.center(0), free));
    EXPECT_TRUE(robot_topo::segmentFree(grid, grid.center(0), grid.center(6), free));
    EXPECT_TRUE(robot_topo::segmentFree(grid, grid.center(0), grid.center(0), free));
}

TEST(TopoGraph, SupportsNonzeroOriginAndSamePoint) {
    Map map;
    map.grid.origin_x = -25.0;
    map.grid.origin_y = 12.0;
    robot_topo::Graph graph(map.grid, map.cells, map.options);
    const auto start = map.point(20, 50);
    expectValid(graph, graph.plan(start, start), start, start);
    EXPECT_EQ(map.grid.cell(start), 50 * map.grid.width + 20);
}

TEST(TopoGraph, ValidatesMapAndOptions) {
    Map map;
    EXPECT_THROW(robot_topo::Graph(map.grid, {}), std::invalid_argument);
    auto options = map.options;
    options.node_spacing = 0.0;
    EXPECT_THROW(robot_topo::Graph(map.grid, map.cells, options), std::invalid_argument);
    options = map.options;
    options.clearance_radius = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(robot_topo::Graph(map.grid, map.cells, options), std::invalid_argument);
    options = map.options;
    options.max_connections = 0;
    EXPECT_THROW(robot_topo::Graph(map.grid, map.cells, options), std::invalid_argument);
    auto grid = map.grid;
    grid.resolution = 0.0;
    EXPECT_THROW(robot_topo::Graph(grid, map.cells), std::invalid_argument);
}
