#include "robot_planner_mpc/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>

#include "robot_planner_mpc/track_skeleton.hpp"

namespace robot_planner_mpc {

namespace {

constexpr double kEdtInf = 1e18;

void edt1d(const double* f, int n, double* d, std::vector<int>& v, std::vector<double>& z) {
  int k = 0;
  v[0] = 0;
  z[0] = -kEdtInf;
  z[1] = kEdtInf;
  for (int q = 1; q < n; ++q) {
    double s = ((f[q] + static_cast<double>(q * q)) - (f[v[k]] + static_cast<double>(v[k] * v[k]))) /
               static_cast<double>(2 * q - 2 * v[k]);
    while (s <= z[k]) {
      --k;
      s = ((f[q] + static_cast<double>(q * q)) - (f[v[k]] + static_cast<double>(v[k] * v[k]))) /
          static_cast<double>(2 * q - 2 * v[k]);
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kEdtInf;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<double>(q)) ++k;
    const double diff = static_cast<double>(q - v[k]);
    d[q] = diff * diff + f[v[k]];
  }
}

// O(W*H) 预计算每个 A* 网格到轨道引导折线的精确欧氏距离 (m)
std::vector<double> buildTrackDistField(const std::vector<Eigen::Vector2d>& guide,
                                        double min_x,
                                        double min_y,
                                        double res,
                                        int w,
                                        int h) {
  const int total = w * h;
  std::vector<double> f(static_cast<size_t>(total), kEdtInf);
  auto mark = [&](const Eigen::Vector2d& p) {
    const int ix = static_cast<int>(std::floor((p.x() - min_x) / res));
    const int iy = static_cast<int>(std::floor((p.y() - min_y) / res));
    if (ix >= 0 && ix < w && iy >= 0 && iy < h) {
      f[static_cast<size_t>(iy * w + ix)] = 0.0;
    }
  };
  for (size_t i = 0; i + 1 < guide.size(); ++i) {
    const Eigen::Vector2d& a = guide[i];
    const Eigen::Vector2d& b = guide[i + 1];
    const double len = (b - a).norm();
    const int steps = std::max(1, static_cast<int>(std::ceil(len / (0.4 * res))));
    for (int s = 0; s <= steps; ++s) {
      mark(a + (static_cast<double>(s) / static_cast<double>(steps)) * (b - a));
    }
  }
  if (!guide.empty()) mark(guide.back());

  const int max_dim = std::max(w, h);
  std::vector<int> v(static_cast<size_t>(max_dim));
  std::vector<double> z(static_cast<size_t>(max_dim + 1));
  std::vector<double> col_in(static_cast<size_t>(h));
  std::vector<double> col_out(static_cast<size_t>(h));
  std::vector<double> tmp(static_cast<size_t>(total), kEdtInf);

  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) col_in[static_cast<size_t>(y)] = f[static_cast<size_t>(y * w + x)];
    edt1d(col_in.data(), h, col_out.data(), v, z);
    for (int y = 0; y < h; ++y) tmp[static_cast<size_t>(y * w + x)] = col_out[static_cast<size_t>(y)];
  }
  std::vector<double> row_out(static_cast<size_t>(w));
  std::vector<double> dist_m(static_cast<size_t>(total), 0.0);
  for (int y = 0; y < h; ++y) {
    edt1d(tmp.data() + static_cast<size_t>(y * w), w, row_out.data(), v, z);
    for (int x = 0; x < w; ++x) {
      dist_m[static_cast<size_t>(y * w + x)] = std::sqrt(std::max(0.0, row_out[static_cast<size_t>(x)])) * res;
    }
  }
  return dist_m;
}

struct QueueNode {
  double f = 0.0;
  int idx = 0;
  bool operator>(const QueueNode& other) const { return f > other.f; }
};

constexpr int kNumDirs = 8;
constexpr double kInvSqrt2 = 0.7071067811865475244;
constexpr int kDx[kNumDirs] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kDy[kNumDirs] = {0, 1, 1, 1, 0, -1, -1, -1};
constexpr double kStep[kNumDirs] = {
    1.0, 1.41421356237, 1.0, 1.41421356237,
    1.0, 1.41421356237, 1.0, 1.41421356237};
constexpr double kCos[kNumDirs] = {
    1.0, kInvSqrt2, 0.0, -kInvSqrt2,
    -1.0, -kInvSqrt2, 0.0, kInvSqrt2};
constexpr double kSin[kNumDirs] = {
    0.0, kInvSqrt2, 1.0, kInvSqrt2,
    0.0, -kInvSqrt2, -1.0, -kInvSqrt2};

}  // namespace

RobotFootprint AStarPlanner::effectiveFootprint() const {
  if (cfg_.use_custom_footprint) {
    return cfg_.footprint;
  }
  return RobotFootprint::fromCircle(cfg_.robot_radius);
}

double AStarPlanner::effectiveSafeMargin() const {
  if (cfg_.use_custom_footprint) {
    return std::max(cfg_.hard_margin + 0.12, cfg_.safe_margin);
  }
  return std::max(0.15, cfg_.safe_distance - cfg_.robot_radius);
}

AStarResult AStarPlanner::plan(const GridEsdfMap& map,
                               const Eigen::Vector2d& start,
                               const Eigen::Vector2d& goal,
                               bool allow_tight_margin,
                               double start_yaw,
                               const std::vector<Eigen::Vector2d>* track_guide) const {
  AStarResult res;
  if (!start.allFinite() || !goal.allFinite()) return res;

  if ((goal - start).norm() < 0.05) {
    const double y = std::isfinite(start_yaw) ? start_yaw : 0.0;
    res.success = true;
    res.reaches_final_goal = true;
    res.raw_path = {start, goal};
    res.raw_yaws = {y, y};
    res.waypoints = {start, goal};
    return res;
  }

  double used_margin = cfg_.hard_margin;
  if (!searchWithMargin(map, start, goal, cfg_.hard_margin, start_yaw, track_guide, res.raw_path, res.raw_yaws)) {
    if (!allow_tight_margin) return res;
    if (!searchWithMargin(map, start, goal, cfg_.tight_margin, start_yaw, track_guide, res.raw_path, res.raw_yaws)) {
      return res;
    }
    res.used_tight_margin = true;
    used_margin = cfg_.tight_margin;
  }

  res.success = true;
  res.waypoints = pruneAndResample(map, res.raw_path, used_margin, track_guide, res.reaches_final_goal);
  return res;
}

bool AStarPlanner::searchWithMargin(const GridEsdfMap& map,
                                    const Eigen::Vector2d& start,
                                    const Eigen::Vector2d& goal,
                                    double margin,
                                    double start_yaw,
                                    const std::vector<Eigen::Vector2d>* track_guide,
                                    std::vector<Eigen::Vector2d>& out_raw,
                                    std::vector<double>& out_yaws) const {
  out_raw.clear();
  out_yaws.clear();
  const double res = std::max(0.05, cfg_.search_resolution);
  const RobotFootprint fp = effectiveFootprint();
  const double safe_margin = effectiveSafeMargin();
  const bool has_local = map.hasLocalEsdf();
  const bool has_static_esdf = map.hasStaticEsdf();
  const bool use_track = (track_guide != nullptr && track_guide->size() >= 2);

  // 全局通道通行半径（使用车体真实半宽 + margin，消除斜走廊 45° 航向锯齿假卡死，
  // 且保持 2D 网格 <10ms 极速搜索；转角姿态与 30cm 偏心车尾保护由势场 + 视线剪枝 + MINCO SE(2) 多圆盘精确执行）
  const double body_half_w = fp.isBox() ? fp.halfWidth() : cfg_.robot_radius;
  const double pass_radius = body_half_w + margin;
  const double safe_radius = body_half_w + safe_margin;
  // 静态实墙核硬阻挡半径：旋转中心到静态实墙距离 < static_hard_wall_r 绝对禁止穿越（杜绝翻墙去盲区绕圈）
  const double static_hard_wall_r = std::max(0.18, body_half_w - 0.04);

  Eigen::Vector2d eff_goal = goal;
  const double pad = use_track ? std::max(1.5, cfg_.track_corridor_half_width + 0.8) : cfg_.window_padding_m;
  double min_x = std::min(start.x(), eff_goal.x());
  double max_x = std::max(start.x(), eff_goal.x());
  double min_y = std::min(start.y(), eff_goal.y());
  double max_y = std::max(start.y(), eff_goal.y());

  if (use_track) {
    // 轨道模式：沿引导折线纳入包围盒；若总跨度超窗上限，沿轨道截断为远期中继点，绝不直切墙体
    const double max_span = std::max(8.0, cfg_.max_window_span_m - 2.0 * pad);
    double bx0 = start.x(), bx1 = start.x(), by0 = start.y(), by1 = start.y();
    eff_goal = track_guide->front();
    for (const auto& gp : *track_guide) {
      const double nx0 = std::min(bx0, gp.x());
      const double nx1 = std::max(bx1, gp.x());
      const double ny0 = std::min(by0, gp.y());
      const double ny1 = std::max(by1, gp.y());
      if ((nx1 - nx0) > max_span || (ny1 - ny0) > max_span) break;
      bx0 = nx0;
      bx1 = nx1;
      by0 = ny0;
      by1 = ny1;
      eff_goal = gp;
    }
    min_x = bx0 - pad;
    max_x = bx1 + pad;
    min_y = by0 - pad;
    max_y = by1 + pad;
  } else {
    min_x -= pad;
    max_x += pad;
    min_y -= pad;
    max_y += pad;
    if ((max_x - min_x) > cfg_.max_window_span_m || (max_y - min_y) > cfg_.max_window_span_m) {
      const Eigen::Vector2d dir = (goal - start).normalized();
      const double cap = std::max(4.0, cfg_.max_window_span_m * 0.5 - pad);
      eff_goal = start + dir * cap;
      min_x = std::min(start.x(), eff_goal.x()) - pad;
      max_x = std::max(start.x(), eff_goal.x()) + pad;
      min_y = std::min(start.y(), eff_goal.y()) - pad;
      max_y = std::max(start.y(), eff_goal.y()) + pad;
    }
  }

  const int w = std::max(4, static_cast<int>(std::ceil((max_x - min_x) / res)) + 1);
  const int h = std::max(4, static_cast<int>(std::ceil((max_y - min_y) / res)) + 1);

  std::vector<double> track_dist;
  const double corridor_limit = std::max(0.25, cfg_.track_corridor_half_width) + 0.5 * res;
  if (use_track) {
    track_dist = buildTrackDistField(*track_guide, min_x, min_y, res, w, h);
  }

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

  // 若终点位于实时激光硬障碍内，判定不可达
  if (has_local && map.isInLocalEsdf(eff_goal.x(), eff_goal.y()) &&
      map.queryDistance(eff_goal.x(), eff_goal.y()) < pass_radius) {
    return false;
  }

  const double start_local_d = has_local ? map.queryDistance(start.x(), start.y()) : 5.0;
  const bool start_in_local_tight = start_local_d < pass_radius;
  const double start_static_d = has_static_esdf ? map.queryStaticDistance(start.x(), start.y()) : 5.0;
  const bool start_in_static_tight = start_static_d < static_hard_wall_r;
  // 脱困半径严格限制在 0.45m 以内，且脱困方向绝不允许跨过任何静态实墙核 (static_d < 0.12m)！
  constexpr double kMaxEscapeDist = 0.45;
  constexpr double kNeverCrossWallCore = 0.12;

  const int total = w * h;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> g_cost(static_cast<size_t>(total), kInf);
  std::vector<int> parent(static_cast<size_t>(total), -1);
  std::vector<int8_t> parent_dir(static_cast<size_t>(total), -1);
  std::vector<uint8_t> closed(static_cast<size_t>(total), 0);

  auto heuristic = [&](int ix, int iy) {
    return std::hypot(static_cast<double>(gx - ix), static_cast<double>(gy - iy)) * res;
  };

  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;
  g_cost[s_idx] = 0.0;
  pq.push(QueueNode{heuristic(sx, sy), s_idx});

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
    const int8_t prev_d = parent_dir[cur.idx];

    for (int dir = 0; dir < kNumDirs; ++dir) {
      const int nx = cx + kDx[dir];
      const int ny = cy + kDy[dir];
      if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
      const int n_idx = flat(nx, ny);
      if (closed[n_idx]) continue;

      const Eigen::Vector2d wp = toWorld(nx, ny);
      const double local_d = has_local ? map.queryDistance(wp.x(), wp.y()) : 5.0;
      const double static_d = has_static_esdf ? map.queryStaticDistance(wp.x(), wp.y()) : 5.0;

      // 0. 先验轨道走廊硬边界：超出 ±corridor_half_width 严禁扩展，杜绝在空旷/栏杆/玻璃区乱绕
      double td = 0.0;
      if (use_track) {
        td = track_dist[static_cast<size_t>(n_idx)];
        if (td > corridor_limit) continue;
      }

      // 1. 静态实墙绝对硬禁穿（轨道模式下贴轨中心 <=0.22m 信任人工审核过的安全轨，仅用实时激光护航）
      if (has_local && has_static_esdf && map.isInStaticMap(wp.x(), wp.y()) && !(use_track && td <= 0.22)) {
        if (!map.isClearedByLiveRay(wp.x(), wp.y())) {
          // 实墙核心 (static_d < 0.12m) 在任何情况下（包括脱困）都严禁踩入！
          if (static_d < kNeverCrossWallCore) continue;
          if (static_d < static_hard_wall_r) {
            const bool escaping_s = start_in_static_tight &&
                                    (wp - start).norm() < kMaxEscapeDist &&
                                    static_d > start_static_d + 0.01;
            if (!escaping_s) continue;
          }
        }
      }

      // 2. 实时局部 ESDF 硬避障判定（若起车贴障，仅允许在 0.45m 内往远离障碍方向脱困）
      if (has_local && map.isInLocalEsdf(wp.x(), wp.y()) && local_d < pass_radius) {
        if (local_d < kNeverCrossWallCore) continue;
        const bool escaping_l = start_in_local_tight &&
                                (wp - start).norm() < kMaxEscapeDist &&
                                local_d > start_local_d + 0.01;
        if (!escaping_l) continue;
      }

      const double seg_len = kStep[dir] * res;
      double step_cost = seg_len;

      // 2b. 轨道强吸附势场（无障碍时死贴轨道中心，遇行人/箱子可平滑绕开至 ±corridor 并迅速回轨）
      if (use_track) {
        step_cost += (cfg_.track_attraction_weight * td * td + 3.0 * td) * seg_len;
      }

      // 3. 航向平滑惩罚（偏好大通过角顺滑弧线，减少折角锯齿）
      if (prev_d >= 0 && prev_d != dir) {
        int d_idx = std::abs(dir - prev_d);
        if (d_idx > 4) d_idx = 8 - d_idx;
        step_cost += cfg_.heading_change_penalty * static_cast<double>(d_idx) * res;
      }

      // 4. 实时局部 ESDF 强居中势场（离障越近斥力按平方陡增，杜绝擦边走）
      if (has_local && local_d < safe_radius) {
        const double denom = std::max(0.12, safe_radius - pass_radius);
        const double pen = std::clamp((safe_radius - local_d) / denom, 0.0, 2.5);
        step_cost += cfg_.esdf_proximity_weight * pen * pen * seg_len;
      }

      // 5. 静态 2D 图 ESDF 居中势场 + 外摆大通过角引导（轨道模式下贴轨时弱化静态噪点干扰）
      const double static_soft_scale = (use_track && td <= 0.25) ? 0.25 : 1.0;
      if (has_static_esdf && map.isInStaticMap(wp.x(), wp.y())) {
        if (static_d < pass_radius) {
          const double depth =
              1.0 + std::clamp((pass_radius - static_d) / std::max(0.08, margin), 0.0, 2.5);
          step_cost += static_soft_scale * cfg_.static_obstacle_penalty * depth * seg_len;
        } else if (static_d < safe_radius) {
          const double denom = std::max(0.12, safe_radius - pass_radius);
          const double pen_s = (safe_radius - static_d) / denom;
          step_cost += static_soft_scale * 0.90 * cfg_.esdf_proximity_weight * pen_s * pen_s * seg_len;
        }
      } else if (map.isStaticOccupied(wp.x(), wp.y())) {
        step_cost += static_soft_scale * cfg_.static_obstacle_penalty * seg_len;
      }

      const double tentative = cur_g + step_cost;
      if (tentative < g_cost[n_idx]) {
        g_cost[n_idx] = tentative;
        parent[n_idx] = cur.idx;
        parent_dir[n_idx] = static_cast<int8_t>(dir);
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

  // 计算平滑全局姿态角 raw_yaws（用局部前向 3 格割线消除 8 邻域阶梯抖动）
  std::vector<double> yaws(rev.size(), 0.0);
  for (size_t i = 0; i < rev.size(); ++i) {
    const size_t i0 = (i >= 2) ? (i - 2) : 0;
    const size_t i1 = std::min(rev.size() - 1, i + 2);
    const Eigen::Vector2d d = rev[i1] - rev[i0];
    if (d.norm() > 1e-4) {
      yaws[i] = std::atan2(d.y(), d.x());
    } else if (i > 0) {
      yaws[i] = yaws[i - 1];
    } else if (std::isfinite(start_yaw)) {
      yaws[i] = start_yaw;
    }
  }
  if (!yaws.empty() && std::isfinite(start_yaw)) {
    yaws.front() = start_yaw;
  }

  out_raw = std::move(rev);
  out_yaws = std::move(yaws);
  return out_raw.size() >= 2;
}

bool AStarPlanner::isLineLocallyFree(const GridEsdfMap& map,
                                     const Eigen::Vector2d& a,
                                     const Eigen::Vector2d& b,
                                     double margin,
                                     const std::vector<Eigen::Vector2d>* track_guide) const {
  const Eigen::Vector2d diff = b - a;
  const double dist = diff.norm();
  if (dist < 1e-6) return true;
  const double cs = diff.x() / dist;
  const double sn = diff.y() / dist;

  // 视线剪枝带额外防擦边净空，保留走廊居中与外摆转弯锚点，绝不削切墙角！
  const double prune_margin = margin + std::max(0.0, cfg_.prune_extra_margin);
  const RobotFootprint fp = effectiveFootprint();
  const bool has_local = map.hasLocalEsdf();
  const bool has_static_esdf = map.hasStaticEsdf();
  const bool use_track = (track_guide != nullptr && track_guide->size() >= 2);
  auto in_local = [&](double x, double y) { return map.isInLocalEsdf(x, y); };
  auto query_local = [&](double x, double y) { return map.queryDistance(x, y); };
  auto in_static = [&](double x, double y) { return map.isInStaticMap(x, y); };
  auto query_static = [&](double x, double y) { return map.queryStaticDistance(x, y); };

  const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.05)));
  for (int i = 1; i < steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const Eigen::Vector2d p = a + t * diff;
    if (use_track && TrackSkeleton::distanceAndClosestPoint(p, *track_guide) > 0.16) {
      return false;
    }
    if (has_local && !fp.isCollisionFree(p, cs, sn, prune_margin, in_local, query_local)) {
      return false;
    }
    if (!use_track) {
      if (has_static_esdf) {
        if (!fp.isCollisionFree(p, cs, sn, prune_margin, in_static, query_static)) {
          return false;
        }
      } else if (map.isStaticOccupied(p.x(), p.y())) {
        return false;
      }
    }
  }
  return true;
}

std::vector<Eigen::Vector2d> AStarPlanner::pruneAndResample(
    const GridEsdfMap& map,
    const std::vector<Eigen::Vector2d>& raw,
    double margin,
    const std::vector<Eigen::Vector2d>* track_guide,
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

  // 2. 贪心视线剪枝（带额外防擦边净空，轨道模式下不切弯脱离轨道中心）
  std::vector<Eigen::Vector2d> pruned;
  pruned.push_back(window.front());
  size_t anchor = 0;
  while (anchor + 1 < window.size()) {
    size_t best = anchor + 1;
    for (size_t j = window.size() - 1; j > anchor + 1; --j) {
      if (isLineLocallyFree(map, window[anchor], window[j], margin, track_guide)) {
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
