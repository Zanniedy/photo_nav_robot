#pragma once

#include <cstdint>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "zhao_lio/zhao_lio.h"

namespace zhao_lio {

// TUM format: t x y z qx qy qz qw (IMU pose in the odometry frame).
class TumWriter {
 public:
  bool open(const std::string& path) { f_.open(path); f_ << std::fixed << std::setprecision(9); return f_.good(); }
  bool is_open() const { return f_.is_open(); }
  void write(double t, const State30& s) {
    if (!f_.is_open()) return;
    const Eigen::Quaterniond q(s.rot);
    f_ << t << ' ' << s.pos.x() << ' ' << s.pos.y() << ' ' << s.pos.z() << ' '
       << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  }
 private:
  std::ofstream f_;
};

class TimingCsv {
 public:
  bool open(const std::string& path) {
    f_.open(path);
    f_ << "time,num_raw,num_down,points_used,rematched,preprocess_ms,downsample_ms,prematch_ms,update_ms,map_ms,total_ms\n";
    f_ << std::fixed << std::setprecision(6);
    return f_.good();
  }
  void write(const ScanResult& r) {
    if (!f_.is_open()) return;
    const auto& t = r.timing;
    f_ << r.time << ',' << r.num_raw << ',' << r.num_downsampled << ',' << r.stats.points_used << ','
       << r.stats.rematched << ',' << t.preprocess_ms << ',' << t.downsample_ms << ',' << t.prematch_ms << ','
       << t.update_ms << ',' << t.map_ms << ',' << t.total_ms << '\n';
  }
 private:
  std::ofstream f_;
};

// Binary PCD v0.7 with x y z float fields. Returns false if the file cannot be written.
inline bool write_pcd(const std::string& path, const std::vector<Eigen::Vector3f>& pts) {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  f << "# .PCD v0.7 - Point Cloud Data file format\n"
    << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
    << "WIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
    << "POINTS " << pts.size() << "\nDATA binary\n";
  for (const auto& p : pts) f.write(reinterpret_cast<const char*>(p.data()), 3 * sizeof(float));
  return static_cast<bool>(f);
}

// Map PCD with an absolute-seconds snapshot timestamp for every retained point.
// A voxel map representative can combine several observations, so this records
// the map snapshot time rather than inventing an original per-return time.
inline bool write_pcd_with_timestamp(const std::string& path, const std::vector<Eigen::Vector3f>& pts,
                                     double timestamp) {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  f << "# .PCD v0.7 - Point Cloud Data file\n"
    << "# timestamp " << std::setprecision(17) << timestamp << "\n"
    << "VERSION 0.7\nFIELDS x y z timestamp\nSIZE 4 4 4 8\nTYPE F F F F\nCOUNT 1 1 1 1\n"
    << "WIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
    << "POINTS " << pts.size() << "\nDATA binary\n";
  for (const auto& p : pts) {
    f.write(reinterpret_cast<const char*>(p.data()), 3 * sizeof(float));
    f.write(reinterpret_cast<const char*>(&timestamp), sizeof(timestamp));
  }
  return static_cast<bool>(f);
}

}  // namespace zhao_lio
