#include "robot_planner_mpc/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace robot_planner_mpc {

namespace {

struct QueueNode {
  double f = 0.0;
  int idx = 0;
  bool operator>(const QueueNode& other) const { return f > other.f; }
};

}  // namespace

AStarResult AStarPlanner::plan(const GridEsdfMap& map,
                               const Eigen::Vector2d& start,
                               const Eigen::Vector2d& goal,
                               bool allow_tight_margin) const {
  AStarResult res;
  if (!start.allFinite() || !goal.allFinite()) return res;

  if ((goal - start).norm() < 0.05) {
    res.success = true;
    res.reaches_final_goal = true;
    res.raw_path = {start, goal};
    res.waypoints = {start, goal};
    return res;
  }

  double used_margin = cfg_.hard_margin;
  if (!searchWithMargin(map, start, goal, cfg_.hard_margin, res.raw_path)) {
    if (!allow_tight_margin) return res;
    if (!searchWithMargin(map, start, goal, cfg_.tight_margin, res.raw_path)) {
      return res;
    }
    res.used_tight_margin = true;
    used_margin = cfg_.tight_margin;
  }

  res.success = true;
  res.waypoints = pruneAndResample(
      map, res.raw_path, cfg_.robot_radius + used_margin, res.reaches_final_goal);
  return res;
}

bool AStarPlanner::searchWithMargin(const GridEsdfMap& map,
                                    const Eigen::Vector2d& start,
                                    const Eigen::Vector2d& goal,
                                    double margin,
                                    std::vector<Eigen::Vector2d>& out_raw) const {
  out_raw.clear();
  const double res = std::max(0.05, cfg_.search_resolution);
  const double clearance = cfg_.robot_radius + margin;

  double min_x = std::min(start.x(), goal.x()) - cfg_.window_padding_m;
  double max_x = std::max(start.x(), goal.x()) + cfg_.window_padding_m;
  double min_y = std::min(start.y(), goal.y()) - cfg_.window_padding_m;
  double max_y = std::max(start.y(), goal.y()) + cfg_.window_padding_m;

  // 若目标极远，先将搜索窗裁到最大跨度内并把窗口目标投影至窗边缘，支持长距离滚动逼近
  Eigen::Vector2d eff_goal = goal;
  if ((max_x - min_x) > cfg_.max_window_span_m || (max_y - min_y) > cfg_.max_window_span_m) {
    const Eigen::Vector2d dir = (goal - start).normalized();
    const double cap = std::max(4.0, cfg_.max_window_span_m * 0.5 - cfg_.window_padding_m);
    eff_goal = start + dir * cap;
    min_x = std::min(start.x(), eff_goal.x()) - cfg_.window_padding_m;
    max_x = std::max(start.x(), eff_goal.x()) + cfg_.window_padding_m;
    min_y = std::min(start.y(), eff_goal.y()) - cfg_.window_padding_m;
    max_y = std::max(start.y(), eff_goal.y()) + cfg_.window_padding_m;
  }

  const int w = std::max(4, static_cast<int>(std::ceil((max_x - min_x) / res)) + 1);
  const int h = std::max(4, static_cast<int>(std::ceil((max_y - min_y) / res)) + 1);

  auto toCell = [&](const Eigen::Vector2d& p, int& ix, int& iy) {
    ix = std::clamp(static_cast<int>(std::floor((p.x() - min_x) / res)), 0, w - 1);
    iy = std::clamp(static_cast<int>(std::floor((p.y() - min_y) / res)), 0, h - 1);
  };
  auto toWorld = [&](int ix, int iy) {
    return Eigen::Vector2d(min_x + (ix + 0.5) * res, min_y + (iy + 0.5) * res);
  };
  auto flat = [&](int ix, int iy) { return iy * w + ix; };

  int sx = 0, sy = 0, gx = 0, gy = 0;
  toCell(start, sx, sy);
  toCell(eff_goal, gx, gy);

  const int s_idx = flat(sx, sy);
  const int g_idx = flat(gx, gy);

  // 若终点位于实时激光硬障碍内，无法到达；若仅在静态图占用内但未落入实时激光硬障碍，允许靠近
  if (map.isInLocalEsdf(eff_goal.x(), eff_goal.y()) &&
      map.queryDistance(eff_goal.x(), eff_goal.y()) < clearance) {
    return false;
  }

  const double start_esdf_dist = map.queryDistance(start.x(), start.y());
  const bool start_in_tight = start_esdf_dist < clearance;

  const int total = w * h;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> g_cost(static_cast<size_t>(total), kInf);
  std::vector<int> parent(static_cast<size_t>(total), -1);
  std::vector<uint8_t> closed(static_cast<size_t>(total), 0);

  auto heuristic = [&](int ix, int iy) {
    return std::hypot(static_cast<double>(gx - ix), static_cast<double>(gy - iy)) * res;
  };

  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;
  g_cost[s_idx] = 0.0;
  pq.push(QueueNode{heuristic(sx, sy), s_idx});

  static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  static constexpr double kStep[8] = {1.0, 1.0, 1.0, 1.0,
                                      1.41421356237, 1.41421356237,
                                      1.41421356237, 1.41421356237};

  int expansions = 0;
  bool found = false;
  while (!pq.empty() && expansions < cfg_.max_expansions) {
    const QueueNode cur = pq.top();
    pq.pop();
    if (closed[cur.idx]) continue;
    closed[cur.idx] = 1;
    ++expansions;

    if (cur.idx == g_idx) {
      found = true;
      break;
    }

    const int cx = cur.idx % w;
    const int cy = cur.idx / w;
    const double cur_g = g_cost[cur.idx];

    for (int dir = 0; dir < 8; ++dir) {
      const int nx = cx + kDx[dir];
      const int ny = cy + kDy[dir];
      if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
      const int n_idx = flat(nx, ny);
      if (closed[n_idx]) continue;

      const Eigen::Vector2d wp = toWorld(nx, ny);
      const double esdf_d = map.queryDistance(wp.x(), wp.y());

      // 实时激光局部 ESDF 硬避障判定（若起车时贴障，允许向远离障碍的方向脱困）
      if (map.isInLocalEsdf(wp.x(), wp.y()) && esdf_d < clearance) {
        const bool escaping = start_in_tight &&
                              (wp - start).norm() < (clearance + 0.20) &&
                              esdf_d >= start_esdf_dist - 0.02;
        if (!escaping) continue;
      }

      double step_cost = kStep[dir] * res;
      // 局部 ESDF 近障平滑惩罚
      if (esdf_d < cfg_.safe_distance) {
        const double pen = (cfg_.safe_distance - esdf_d) / std::max(cfg_.safe_distance, 0.1);
        step_cost += cfg_.esdf_proximity_weight * pen * pen * res;
      }
      // 静态 2D 图软先验代价（高代价引导走已知走廊，但不硬封死，允许靠近由实时感知验证）
      if (map.isStaticOccupied(wp.x(), wp.y())) {
        step_cost += cfg_.static_obstacle_penalty * res;
      }

      const double tentative = cur_g + step_cost;
      if (tentative < g_cost[n_idx]) {
        g_cost[n_idx] = tentative;
        parent[n_idx] = cur.idx;
        pq.push(QueueNode{tentative + heuristic(nx, ny), n_idx});
      }
    }
  }

  if (!found) return false;

  std::vector<Eigen::Vector2d> rev;
  int cur = g_idx;
  while (cur != -1) {
    rev.push_back(toWorld(cur % w, cur / w));
    cur = parent[cur];
  }
  std::reverse(rev.begin(), rev.end());
  if (!rev.empty()) {
    rev.front() = start;
    rev.back() = eff_goal;
  }
  out_raw = std::move(rev);
  return out_raw.size() >= 2;
}

bool AStarPlanner::isLineLocallyFree(const GridEsdfMap& map,
                                     const Eigen::Vector2d& a,
                                     const Eigen::Vector2d& b,
                                     double clearance) const {
  const double dist = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.05)));
  for (int i = 1; i < steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const Eigen::Vector2d p = a + t * (b - a);
    if (map.isInLocalEsdf(p.x(), p.y()) && map.queryDistance(p.x(), p.y()) < clearance) {
      return false;
    }
    // 视线剪枝同时不穿越静态障碍，除非原折线本来就在穿静态软障
    if (map.isStaticOccupied(p.x(), p.y())) {
      return false;
    }
  }
  return true;
}

std::vector<Eigen::Vector2d> AStarPlanner::pruneAndResample(
    const GridEsdfMap& map,
    const std::vector<Eigen::Vector2d>& raw,
    double clearance,
    bool& reaches_final_goal) const {
  if (raw.size() <= 2) {
    reaches_final_goal = true;
    return raw;
  }

  // 1. 截断到滚动优化视界 local_horizon_m 内
  std::vector<Eigen::Vector2d> window;
  window.push_back(raw.front());
  double arc = 0.0;
  reaches_final_goal = true;
  for (size_t i = 1; i < raw.size(); ++i) {
    const double seg = (raw[i] - raw[i - 1]).norm();
    if (arc + seg >= cfg_.local_horizon_m && i + 1 < raw.size()) {
      const double rem = std::max(0.0, cfg_.local_horizon_m - arc);
      const double ratio = (seg > 1e-6) ? (rem / seg) : 0.0;
      window.push_back(raw[i - 1] + ratio * (raw[i] - raw[i - 1]));
      reaches_final_goal = false;
      break;
    }
    arc += seg;
    window.push_back(raw[i]);
  }

  // 2. 贪心视线剪枝（保留转角锚点）
  std::vector<Eigen::Vector2d> pruned;
  pruned.push_back(window.front());
  size_t anchor = 0;
  while (anchor + 1 < window.size()) {
    size_t best = anchor + 1;
    for (size_t j = window.size() - 1; j > anchor + 1; --j) {
      if (isLineLocallyFree(map, window[anchor], window[j], clearance)) {
        best = j;
        break;
      }
    }
    pruned.push_back(window[best]);
    anchor = best;
  }

  // 3. 按弧长等距重采样为 M 段 (2 <= M <= max_segments)，供 MINCO 均匀优化
  std::vector<double> cum_s(pruned.size(), 0.0);
  for (size_t i = 1; i < pruned.size(); ++i) {
    cum_s[i] = cum_s[i - 1] + (pruned[i] - pruned[i - 1]).norm();
  }
  const double total_len = cum_s.back();
  if (total_len < 0.05) {
    return {pruned.front(), pruned.back()};
  }

  int num_segs = static_cast<int>(std::round(total_len / std::max(0.25, cfg_.segment_length_m)));
  num_segs = std::clamp(num_segs, 2, std::max(2, cfg_.max_segments));

  std::vector<Eigen::Vector2d> resampled;
  resampled.reserve(static_cast<size_t>(num_segs) + 1);
  resampled.push_back(pruned.front());
  size_t seg_idx = 0;
  for (int k = 1; k < num_segs; ++k) {
    const double target_s = total_len * static_cast<double>(k) / static_cast<double>(num_segs);
    while (seg_idx + 1 < cum_s.size() && cum_s[seg_idx + 1] < target_s) {
      ++seg_idx;
    }
    const double s0 = cum_s[seg_idx];
    const double s1 = cum_s[seg_idx + 1];
    const double r = (s1 > s0 + 1e-9) ? ((target_s - s0) / (s1 - s0)) : 0.0;
    resampled.push_back(pruned[seg_idx] + r * (pruned[seg_idx + 1] - pruned[seg_idx]));
  }
  resampled.push_back(pruned.back());
  return resampled;
}

}  // namespace robot_planner_mpc
