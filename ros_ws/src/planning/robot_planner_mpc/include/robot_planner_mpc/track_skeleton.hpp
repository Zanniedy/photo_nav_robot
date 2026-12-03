#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_planner_mpc {

struct TrackNode {
  std::string id;
  Eigen::Vector2d pos = Eigen::Vector2d::Zero();
};

struct TrackEdge {
  int u = -1;
  int v = -1;
};

// 先验轨道骨架（无向加权路网图）：
//   支持从地图目录 tracks.json 热重载，提供：
//   1. 起终点投影到最近轨道边并沿骨架 Dijkstra 求最短引导折线；
//   2. 任意世界坐标到引导折线的精确垂距与最近点查询（供 A* 强吸附走廊 + MINCO 弹性回轨）。
class TrackSkeleton {
public:
  bool loadFromJsonFile(const std::string& json_path, std::string* err = nullptr);
  bool reloadIfModified(std::string* err = nullptr);
  void clear();

  void setGraph(std::vector<TrackNode> nodes,
                std::vector<TrackEdge> edges,
                bool enabled = true,
                double corridor_half_width = 0.75);

  bool empty() const { return nodes_.empty(); }
  bool hasEdges() const { return !edges_.empty(); }
  bool enabled() const { return enabled_; }
  void setEnabled(bool enabled) { enabled_ = enabled; }
  double corridorHalfWidth() const { return corridor_half_width_; }
  void setCorridorHalfWidth(double half_width);

  const std::vector<TrackNode>& nodes() const { return nodes_; }
  const std::vector<TrackEdge>& edges() const { return edges_; }
  const std::string& jsonPath() const { return json_path_; }

  // 计算从 start -> 最近轨道 -> 骨架最短路径 -> 最近轨道 -> goal 的密采样引导折线。
  // 若骨架为空或起终点与骨架不连通返回 false。
  bool planGuidePolyline(const Eigen::Vector2d& start,
                         const Eigen::Vector2d& goal,
                         std::vector<Eigen::Vector2d>& out_polyline,
                         double spacing = 0.25) const;

  // 点到折线的精确最小欧氏距离与最近点。
  static double distanceAndClosestPoint(const Eigen::Vector2d& p,
                                        const std::vector<Eigen::Vector2d>& polyline,
                                        Eigen::Vector2d* closest_out = nullptr);

private:
  struct Projection {
    bool valid = false;
    int edge_idx = -1;     // >=0 表示落在某条边上，-1 表示仅落在孤立节点上
    int node_idx = -1;
    double t = 0.0;        // 边上归一化参数 [0, 1]
    Eigen::Vector2d pos = Eigen::Vector2d::Zero();
    double dist = 0.0;
  };

  Projection projectOntoGraph(const Eigen::Vector2d& p) const;
  static void appendResampled(std::vector<Eigen::Vector2d>& out,
                              const Eigen::Vector2d& target,
                              double spacing);

  std::string json_path_;
  int64_t last_mtime_ns_ = 0;
  bool enabled_ = true;
  double corridor_half_width_ = 0.75;
  std::vector<TrackNode> nodes_;
  std::vector<TrackEdge> edges_;
};

}  // namespace robot_planner_mpc
