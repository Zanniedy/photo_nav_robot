#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <filesystem>
#include <string>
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

  // 根据最新实时激光障碍点（map 系）在车体周边更新精确 2D 欧氏距离场 (ESDF)
  void updateLocalScanPoints(const Eigen::Vector2d& center_world,
                             const std::vector<Eigen::Vector2d>& obstacles_world,
                             double half_size_m = 4.0,
                             double resolution_m = 0.05);

  bool hasStaticMap() const { return static_w_ > 0 && static_h_ > 0; }
  bool hasLocalEsdf() const { return local_w_ > 0 && local_h_ > 0; }

  double staticResolution() const { return static_res_; }
  double localResolution() const { return local_res_; }
  int localWidth() const { return local_w_; }
  int localHeight() const { return local_h_; }
  double localOriginX() const { return local_origin_x_; }
  double localOriginY() const { return local_origin_y_; }
  const std::vector<uint8_t>& localOccupancy() const { return local_occ_; }

  bool isStaticOccupied(double wx, double wy) const;
  bool isInLocalEsdf(double wx, double wy) const;

  // 查询到最近实时障碍的精确欧氏距离（局部 ESDF 外返回大安全值 default_outside_dist_）
  double queryDistance(double wx, double wy) const;

  // 双线性插值查询精确距离与指向远离障碍方向的平滑梯度
  void queryDistanceAndGrad(double wx, double wy, double& dist, Eigen::Vector2d& grad) const;

private:
  // Felzenszwalb-Huttenlocher 1D 精确平方欧氏距离变换，严格 O(n)
  static void edt1d(const std::vector<double>& f, std::vector<double>& d,
                    std::vector<int>& v, std::vector<double>& z);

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

  int local_w_ = 0;
  int local_h_ = 0;
  double local_res_ = 0.05;
  double local_origin_x_ = 0.0;
  double local_origin_y_ = 0.0;
  std::vector<uint8_t> local_occ_;
  std::vector<double> local_dist_;
  double default_outside_dist_ = 5.0;
};

}  // namespace robot_planner_mpc
