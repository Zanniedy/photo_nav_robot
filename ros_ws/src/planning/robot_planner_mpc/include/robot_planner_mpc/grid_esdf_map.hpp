#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace robot_planner_mpc {

class GridEsdfMap {
public:
  // 加载静态 2D 地图（map.yaml + P5 map.pgm），仅作软先验代价，不用于远处硬封路
  bool loadStaticMapYaml(const std::string& yaml_path, std::string* err = nullptr);

  // 检测静态图 map.pgm mtime 是否变化，变化则自动重载
  bool reloadIfModified(std::string* err = nullptr);

  // 直接从内存写入静态栅格（主要用于单元测试）
  void setStaticGridForTest(int width, int height, double resolution,
                            double origin_x, double origin_y,
                            const std::vector<uint8_t>& occ);

  // 根据最新实时激光障碍点（map 系）在车体周边更新精确 2D 欧氏距离场 (ESDF)（无记忆单帧版）
  void updateLocalScanPoints(const Eigen::Vector2d& center_world,
                             const std::vector<Eigen::Vector2d>& obstacles_world,
                             double half_size_m = 4.0,
                             double resolution_m = 0.05);

  // 带世界系时序记忆与实测射线清除的局部 ESDF 更新：
  // 专治 Mid-70 等前向窄视场雷达（~70°）转弯路过柱子/桌腿时，侧方盲区障碍瞬间消失导致蹭障的问题。
  // - obstacles_world: 本帧实测障碍点（刷新对应世界格时间戳）
  // - free_ray_ends_world: 本帧有限测距射线确认空闲的终点（仅在实测视场内做射线清除，盲区 +inf 不清除）
  // - memory_sec: 盲区障碍在局部窗口内保留时长（<=0 退化为无记忆单帧模式）
  void updateLocalScanPointsWithMemory(
      const Eigen::Vector2d& center_world,
      const Eigen::Vector2d& sensor_world,
      const std::vector<Eigen::Vector2d>& obstacles_world,
      const std::vector<Eigen::Vector2d>& free_ray_ends_world,
      double now_sec,
      double memory_sec,
      double half_size_m = 4.0,
      double resolution_m = 0.05);

  void clearObstacleMemory() {
    mem_obstacles_.clear();
    live_cleared_cells_.clear();
  }
  size_t rememberedObstacleCount() const { return mem_obstacles_.size(); }

  bool hasStaticMap() const { return static_w_ > 0 && static_h_ > 0; }
  bool hasStaticEsdf() const {
    return hasStaticMap() && static_dist_.size() == static_occ_.size();
  }
  bool hasLocalEsdf() const { return local_w_ > 0 && local_h_ > 0; }

  double staticResolution() const { return static_res_; }
  double localResolution() const { return local_res_; }
  int localWidth() const { return local_w_; }
  int localHeight() const { return local_h_; }
  double localOriginX() const { return local_origin_x_; }
  double localOriginY() const { return local_origin_y_; }
  const std::vector<uint8_t>& localOccupancy() const { return local_occ_; }

  bool isStaticOccupied(double wx, double wy) const;
  bool isInStaticMap(double wx, double wy) const;
  bool isInLocalEsdf(double wx, double wy) const;

  // 该世界位置是否曾被实时激光有限射线明确打穿证实为空闲（用于区分“真搬走的旧障碍”与“盲区实墙”）
  bool isClearedByLiveRay(double wx, double wy) const;

  // 查询到最近静态地图障碍的精确欧氏距离（地图外返回大安全值 default_outside_dist_）
  double queryStaticDistance(double wx, double wy) const;

  // 双线性插值查询静态地图精确距离与远离静态障碍方向的梯度
  void queryStaticDistanceAndGrad(double wx, double wy, double& dist, Eigen::Vector2d& grad) const;

  // 查询到最近实时障碍的精确欧氏距离（局部 ESDF 外返回大安全值 default_outside_dist_）
  double queryDistance(double wx, double wy) const;

  // 双线性插值查询精确距离与指向远离障碍方向的平滑梯度
  void queryDistanceAndGrad(double wx, double wy, double& dist, Eigen::Vector2d& grad) const;

private:
  // Felzenszwalb-Huttenlocher 1D 精确平方欧氏距离变换，严格 O(n)
  static void edt1d(const std::vector<double>& f, std::vector<double>& d,
                    std::vector<int>& v, std::vector<double>& z);
  static int64_t packWorldCell(int32_t gx, int32_t gy);
  static void unpackWorldCell(int64_t key, int32_t& gx, int32_t& gy);
  void computeEsdf2d(int w, int h, double res, const std::vector<uint8_t>& occ,
                     bool any_obs, std::vector<double>& out_dist) const;
  void computeStaticEsdf();
  void computeLocalEsdfFromOccupancy(bool any_obs);

  double sampleStaticCell(int ix, int iy) const;
  double sampleLocalCell(int ix, int iy) const;

  std::string yaml_path_;
  std::string pgm_path_;
  std::filesystem::file_time_type last_pgm_mtime_{};
  bool has_mtime_ = false;

  int static_w_ = 0;
  int static_h_ = 0;
  double static_res_ = 0.05;
  double static_origin_x_ = 0.0;
  double static_origin_y_ = 0.0;
  std::vector<uint8_t> static_occ_;  // 1=静态占用, 0=空闲或未知
  std::vector<double> static_dist_;  // 静态图精确 2D ESDF (m)

  int local_w_ = 0;
  int local_h_ = 0;
  double local_res_ = 0.05;
  double local_origin_x_ = 0.0;
  double local_origin_y_ = 0.0;
  std::vector<uint8_t> local_occ_;
  std::vector<double> local_dist_;
  double default_outside_dist_ = 5.0;

  // 世界对齐局部动态障碍记忆表：key = packWorldCell(gx, gy), value = 最近观测时间 (s)
  double mem_res_ = 0.0;
  std::unordered_map<int64_t, double> mem_obstacles_;
  // 被实测有限激光射线明确打穿确认空闲的世界格（分辨率 0.15m，TTL 控制，用于区分旧静态障碍与盲区实墙）
  static constexpr double kClearedCellRes = 0.15;
  std::unordered_map<int64_t, double> live_cleared_cells_;
};

}  // namespace robot_planner_mpc
