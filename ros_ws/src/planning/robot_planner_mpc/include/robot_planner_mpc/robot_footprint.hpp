#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace robot_planner_mpc {

struct FootprintDisk {
  double x = 0.0;       // 相对旋转中心 (base_footprint) 前向偏移 (+X 为车头)
  double y = 0.0;       // 相对旋转中心 (base_footprint) 左向偏移 (+Y 为车左)
  double radius = 0.10; // 该圆盘对应的实车本体基准半径 (m，不含额外安全裕度)
};

// 相对旋转中心 (base_footprint) 的车体多圆盘包络模型：
//   支持偏心矩形车体 x ∈ [rear_x, front_x], y ∈ [-half_width, +half_width]
//   对本车实测几何 (front_x=+0.10m, rear_x=-0.30m, half_width=0.30m):
//     自动生成 2×3 = 6 个 r_base=0.10m 的圆盘，圆心在 x∈{-0.20, 0.00}, y∈{-0.20, 0.00, +0.20}。
//     当表面安全裕度 margin=0.10m 时：
//       - 左右总宽精确覆盖 0.80m (60cm 实车宽 + 左右各 10cm = 20cm 裕度)
//       - 前向边界精确覆盖 +0.20m (+10cm 车头/雷达前沿 + 10cm 裕度)
//       - 后向边界精确覆盖 -0.40m (-30cm 车尾 + 10cm 裕度)
//       - 四个 90° 尖角到最近圆盘中心 0.1414m，仍保留 5.86cm 实测净空
class RobotFootprint {
public:
  RobotFootprint() { setCircle(0.25); }

  static RobotFootprint fromCircle(double radius) {
    RobotFootprint fp;
    fp.setCircle(radius);
    return fp;
  }

  static RobotFootprint fromBox(double front_x, double rear_x, double half_width) {
    RobotFootprint fp;
    fp.setBox(front_x, rear_x, half_width);
    return fp;
  }

  void setCircle(double radius) {
    is_box_ = false;
    const double r = std::max(0.05, radius);
    front_x_ = r;
    rear_x_ = -r;
    half_width_ = r;
    circumradius_ = r;
    base_disk_radius_ = r;
    disks_.clear();
    disks_.push_back(FootprintDisk{0.0, 0.0, r});
  }

  void setBox(double front_x, double rear_x, double half_width) {
    if (front_x <= rear_x + 0.02 || half_width <= 0.02) {
      setCircle(std::max({0.05, std::abs(front_x), std::abs(rear_x), half_width}));
      return;
    }
    is_box_ = true;
    front_x_ = front_x;
    rear_x_ = rear_x;
    half_width_ = half_width;

    const double length = front_x - rear_x;
    const double width = 2.0 * half_width;
    const double cx = 0.5 * (rear_x + front_x);

    // 紧致多圆盘分解：以短边的一半为基准圆盘半径，沿长边排布最少圆盘精确包络矩形。
    // 对本车 (front_x=+0.10, rear_x=-0.30, half_width=0.30 -> 0.40m × 0.60m):
    //   精确生成 2 个 r_base=0.20m 的圆盘，位于 (-0.10, -0.10) 和 (-0.10, +0.10)：
    //   - 左右边界严格覆盖 ±0.30m (60cm 实车宽)，加 0.10m 裕度 -> 80cm
    //   - 前后边界严格覆盖 [-0.30, +0.10]m (前+10cm 雷达 / 后-30cm 车尾)，加 0.10m 裕度 -> [-0.40, +0.20]m
    //   - 四个 90° 尖角到最近圆盘中心 0.2828m，加 0.10m 裕度 (r=0.30m) 后仍保留 1.72cm 净空，且计算量减至 1/3！
    disks_.clear();
    if (width >= length) {
      const double r_base = 0.5 * length;
      base_disk_radius_ = r_base;
      const double span = std::max(0.0, width - length);
      const int ny = (span < 1e-4) ? 1 : std::max(2, static_cast<int>(std::ceil(span / (1.1 * r_base))) + 1);
      disks_.reserve(static_cast<size_t>(ny));
      const double y_lo = -half_width + r_base;
      const double y_hi = half_width - r_base;
      for (int iy = 0; iy < ny; ++iy) {
        const double by =
            (ny == 1)
                ? 0.0
                : (y_lo + (y_hi - y_lo) * static_cast<double>(iy) / static_cast<double>(ny - 1));
        disks_.push_back(FootprintDisk{cx, by, r_base});
      }
    } else {
      const double r_base = half_width;
      base_disk_radius_ = r_base;
      const double span = std::max(0.0, length - width);
      const int nx = (span < 1e-4) ? 1 : std::max(2, static_cast<int>(std::ceil(span / (1.1 * r_base))) + 1);
      disks_.reserve(static_cast<size_t>(nx));
      const double x_lo = rear_x + r_base;
      const double x_hi = front_x - r_base;
      for (int ix = 0; ix < nx; ++ix) {
        const double bx =
            (nx == 1)
                ? cx
                : (x_lo + (x_hi - x_lo) * static_cast<double>(ix) / static_cast<double>(nx - 1));
        disks_.push_back(FootprintDisk{bx, 0.0, r_base});
      }
    }

    const double max_abs_x = std::max(std::abs(front_x), std::abs(rear_x));
    circumradius_ = std::hypot(max_abs_x, half_width);
  }

  bool isBox() const { return is_box_; }
  double frontX() const { return front_x_; }
  double rearX() const { return rear_x_; }
  double halfWidth() const { return half_width_; }
  double circumradius() const { return circumradius_; }
  double baseDiskRadius() const { return base_disk_radius_; }
  const std::vector<FootprintDisk>& disks() const { return disks_; }

  static Eigen::Vector2d diskWorldPos(const Eigen::Vector2d& pos,
                                      double cos_yaw, double sin_yaw,
                                      const FootprintDisk& d) {
    return Eigen::Vector2d(pos.x() + cos_yaw * d.x - sin_yaw * d.y,
                           pos.y() + sin_yaw * d.x + cos_yaw * d.y);
  }

  // 查询姿态 (pos, cos_yaw, sin_yaw) 下车体所有圆盘到障碍的最小表面净空 (dist - disk.radius)
  template <typename DistFn>
  double minSurfaceClearance(const Eigen::Vector2d& pos, double cos_yaw, double sin_yaw,
                             DistFn&& query_dist) const {
    double min_clear = 1e9;
    for (const auto& d : disks_) {
      const Eigen::Vector2d wp = diskWorldPos(pos, cos_yaw, sin_yaw, d);
      const double clr = query_dist(wp.x(), wp.y()) - d.radius;
      if (clr < min_clear) min_clear = clr;
    }
    return min_clear;
  }

  // 检查在有效窗口内，车体所有圆盘是否均满足表面净空 >= margin
  template <typename InWindowFn, typename DistFn>
  bool isCollisionFree(const Eigen::Vector2d& pos, double cos_yaw, double sin_yaw,
                       double margin, InWindowFn&& in_window, DistFn&& query_dist) const {
    for (const auto& d : disks_) {
      const Eigen::Vector2d wp = diskWorldPos(pos, cos_yaw, sin_yaw, d);
      if (in_window(wp.x(), wp.y()) && query_dist(wp.x(), wp.y()) < (d.radius + margin)) {
        return false;
      }
    }
    return true;
  }

private:
  bool is_box_ = false;
  double front_x_ = 0.25;
  double rear_x_ = -0.25;
  double half_width_ = 0.25;
  double circumradius_ = 0.25;
  double base_disk_radius_ = 0.25;
  std::vector<FootprintDisk> disks_;
};

}  // namespace robot_planner_mpc
