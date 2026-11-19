#include <gtest/gtest.h>
#include <nav2_core/global_planner.hpp>
#include <pluginlib/class_loader.hpp>

TEST(TopoPlugin, LoadsThroughNav2PluginInterface) {
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
    auto planner = loader.createUniqueInstance("robot_topo_planner/TopoPlanner");
    EXPECT_NE(planner.get(), nullptr);
}
