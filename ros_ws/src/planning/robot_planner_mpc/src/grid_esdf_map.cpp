#include "robot_planner_mpc/grid_esdf_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

namespace robot_planner_mpc {

namespace {

std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string stripQuotes(const std::string& s) {
  std::string t = trim(s);
  if (t.size() >= 2 &&
      ((t.front() == '"' && t.back() == '"') || (t.front() == '\'' && t.back() == '\''))) {
    return t.substr(1, t.size() - 2);
  }
  return t;
}

bool readPgmToken(std::istream& in, std::string& tok) {
  tok.clear();
  char c = 0;
  while (in.get(c)) {
    if (c == '#') {
      std::string dummy;
      std::getline(in, dummy);
      continue;
    }
    if (std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }
    tok.push_back(c);
    while (in.get(c)) {
      if (std::isspace(static_cast<unsigned char>(c))) {
        break;
      }
      if (c == '#') {
        std::string dummy;
        std::getline(in, dummy);
        break;
      }
      tok.push_back(c);
    }
    return true;
  }
  return false;
}

}  // namespace

bool GridEsdfMap::loadStaticMapYaml(const std::string& yaml_path, std::string* err) {
  std::ifstream ifs(yaml_path);
  if (!ifs.is_open()) {
    if (err) *err = "无法打开 map.yaml: " + yaml_path;
    return false;
  }

  std::string image_rel = "map.pgm";
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double occupied_thresh = 0.65;
  int negate = 0;

  std::string line;
  while (std::getline(ifs, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    const std::string key = trim(line.substr(0, colon));
    const std::string val = trim(line.substr(colon + 1));
    if (key == "image") {
      image_rel = stripQuotes(val);
    } else if (key == "resolution") {
      resolution = std::stod(val);
    } else if (key == "occupied_thresh") {
      occupied_thresh = std::stod(val);
    } else if (key == "negate") {
      negate = std::stoi(val);
    } else if (key == "origin") {
      std::string inner = val;
      for (char& ch : inner) {
        if (ch == '[' || ch == ']' || ch == ',') ch = ' ';
      }
      std::istringstream iss(inner);
      double ox = 0.0, oy = 0.0;
      if (iss >> ox >> oy) {
        origin_x = ox;
        origin_y = oy;
      }
    }
  }

  if (resolution <= 1e-6) {
    if (err) *err = "无效的地图分辨率";
    return false;
  }

  std::filesystem::path ypath(yaml_path);
  std::filesystem::path img_path(image_rel);
  if (img_path.is_relative()) {
    img_path = ypath.parent_path() / img_path;
  }

  std::ifstream pgm(img_path, std::ios::binary);
  if (!pgm.is_open()) {
    if (err) *err = "无法打开 PGM 地图: " + img_path.string();
    return false;
  }

  std::string magic, tok_w, tok_h, tok_max;
  if (!readPgmToken(pgm, magic) || !readPgmToken(pgm, tok_w) ||
      !readPgmToken(pgm, tok_h) || !readPgmToken(pgm, tok_max)) {
    if (err) *err = "PGM 文件头解析失败";
    return false;
  }
  if (magic != "P5") {
    if (err) *err = "仅支持二进制 P5 格式 PGM，实际为: " + magic;
    return false;
  }

  const int w = std::stoi(tok_w);
  const int h = std::stoi(tok_h);
  const int maxval = std::stoi(tok_max);
  if (w <= 0 || h <= 0 || maxval <= 0 || maxval > 255) {
    if (err) *err = "PGM 尺寸或最大灰度非法";
    return false;
  }

  const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
  std::vector<uint8_t> pixels(n);
  pgm.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(n));
  if (static_cast<size_t>(pgm.gcount()) != n) {
    if (err) *err = "PGM 像素数据长度不足";
    return false;
  }

  // PGM 行 0 为图像顶部（对应地图最大 Y），转换为 ROS OccupancyGrid 顺序（行 0 = 最小 Y）
  std::vector<uint8_t> occ(n, 0);
  for (int row = 0; row < h; ++row) {
    const int pgm_row = h - 1 - row;
    for (int col = 0; col < w; ++col) {
      const uint8_t px = pixels[static_cast<size_t>(pgm_row) * w + col];
      const double p_occ = negate ? (static_cast<double>(px) / 255.0)
                                  : (static_cast<double>(255 - px) / 255.0);
      occ[static_cast<size_t>(row) * w + col] = (p_occ >= occupied_thresh) ? 1 : 0;
    }
  }

  yaml_path_ = yaml_path;
  pgm_path_ = img_path.string();
  std::error_code ec;
  const auto mtime = std::filesystem::last_write_time(img_path, ec);
  if (!ec) {
    last_pgm_mtime_ = mtime;
    has_mtime_ = true;
  }
  static_w_ = w;
  static_h_ = h;
  static_res_ = resolution;
  static_origin_x_ = origin_x;
  static_origin_y_ = origin_y;
  static_occ_ = std::move(occ);
  computeStaticEsdf();
  return true;
}

bool GridEsdfMap::reloadIfModified(std::string* err) {
  if (yaml_path_.empty() || pgm_path_.empty()) return false;
  std::error_code ec;
  const auto mtime = std::filesystem::last_write_time(pgm_path_, ec);
  if (ec) return false;
  if (has_mtime_ && mtime == last_pgm_mtime_) return false;
  return loadStaticMapYaml(yaml_path_, err);
}

void GridEsdfMap::setStaticGridForTest(int width, int height, double resolution,
                                       double origin_x, double origin_y,
                                       const std::vector<uint8_t>& occ) {
  static_w_ = width;
  static_h_ = height;
  static_res_ = resolution;
  static_origin_x_ = origin_x;
  static_origin_y_ = origin_y;
  static_occ_ = occ;
  computeStaticEsdf();
}

bool GridEsdfMap::isStaticOccupied(double wx, double wy) const {
  if (!hasStaticMap()) return false;
  const int ix = static_cast<int>(std::floor((wx - static_origin_x_) / static_res_));
  const int iy = static_cast<int>(std::floor((wy - static_origin_y_) / static_res_));
  if (ix < 0 || ix >= static_w_ || iy < 0 || iy >= static_h_) return false;
  return static_occ_[static_cast<size_t>(iy) * static_w_ + ix] != 0;
}

bool GridEsdfMap::isInStaticMap(double wx, double wy) const {
  if (!hasStaticMap()) return false;
  const double gx = (wx - static_origin_x_) / static_res_;
  const double gy = (wy - static_origin_y_) / static_res_;
  return gx >= 0.0 && gx < static_cast<double>(static_w_) &&
         gy >= 0.0 && gy < static_cast<double>(static_h_);
}

bool GridEsdfMap::isInLocalEsdf(double wx, double wy) const {
  if (!hasLocalEsdf()) return false;
  const double gx = (wx - local_origin_x_) / local_res_;
  const double gy = (wy - local_origin_y_) / local_res_;
  return gx >= 0.0 && gx < static_cast<double>(local_w_) &&
         gy >= 0.0 && gy < static_cast<double>(local_h_);
}

bool GridEsdfMap::isClearedByLiveRay(double wx, double wy) const {
  if (live_cleared_cells_.empty()) return false;
  const int32_t gx = static_cast<int32_t>(std::floor(wx / kClearedCellRes));
  const int32_t gy = static_cast<int32_t>(std::floor(wy / kClearedCellRes));
  return live_cleared_cells_.find(packWorldCell(gx, gy)) != live_cleared_cells_.end();
}

void GridEsdfMap::edt1d(const std::vector<double>& f, std::vector<double>& d,
                        std::vector<int>& v, std::vector<double>& z) {
  const int n = static_cast<int>(f.size());
  if (n <= 0) return;
  constexpr double kInf = 1e18;
  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    if (f[q] >= kInf * 0.5) continue;
    double s = 0.0;
    while (true) {
      const int r = v[k];
      if (f[r] >= kInf * 0.5) {
        if (k == 0) {
          v[0] = q;
          z[0] = -kInf;
          z[1] = kInf;
          break;
        }
        --k;
        continue;
      }
      s = ((f[q] + static_cast<double>(q * q)) - (f[r] + static_cast<double>(r * r))) /
          (2.0 * static_cast<double>(q - r));
      if (s <= z[k]) {
        if (k == 0) {
          v[0] = q;
          z[0] = -kInf;
          z[1] = kInf;
          break;
        }
        --k;
      } else {
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = kInf;
        break;
      }
    }
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<double>(q)) ++k;
    const int r = v[k];
    if (f[r] >= kInf * 0.5) {
      d[q] = kInf;
    } else {
      const double diff = static_cast<double>(q - r);
      d[q] = diff * diff + f[r];
    }
  }
}

int64_t GridEsdfMap::packWorldCell(int32_t gx, int32_t gy) {
  return (static_cast<int64_t>(gx) << 32) | static_cast<uint32_t>(gy);
}

void GridEsdfMap::unpackWorldCell(int64_t key, int32_t& gx, int32_t& gy) {
  gx = static_cast<int32_t>(key >> 32);
  gy = static_cast<int32_t>(static_cast<uint32_t>(key & 0xFFFFFFFFLL));
}

void GridEsdfMap::computeEsdf2d(int w, int h, double res, const std::vector<uint8_t>& occ,
                                bool any_obs, std::vector<double>& out_dist) const {
  const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
  out_dist.assign(total, default_outside_dist_);
  if (!any_obs || w <= 0 || h <= 0 || occ.size() != total) {
    return;
  }

  constexpr double kInf = 1e18;
  std::vector<double> col_pass(total, kInf);
  const int max_dim = std::max(w, h);
  std::vector<double> f_col(static_cast<size_t>(h)), d_col(static_cast<size_t>(h));
  std::vector<double> f_row(static_cast<size_t>(w)), d_row(static_cast<size_t>(w));
  std::vector<double> z(static_cast<size_t>(max_dim + 1));
  std::vector<int> v(static_cast<size_t>(max_dim));

  // 第一趟：按列（沿 Y 方向）做 1D 精确平方距离变换
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      f_col[y] = occ[static_cast<size_t>(y) * w + x] ? 0.0 : kInf;
    }
    edt1d(f_col, d_col, v, z);
    for (int y = 0; y < h; ++y) {
      col_pass[static_cast<size_t>(y) * w + x] = d_col[y];
    }
  }

  // 第二趟：按行（沿 X 方向）做 1D 精确平方距离变换
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      f_row[x] = col_pass[static_cast<size_t>(y) * w + x];
    }
    edt1d(f_row, d_row, v, z);
    for (int x = 0; x < w; ++x) {
      const double dist_m =
          (d_row[x] >= kInf * 0.5) ? default_outside_dist_ : (std::sqrt(d_row[x]) * res);
      out_dist[static_cast<size_t>(y) * w + x] = std::min(dist_m, default_outside_dist_);
    }
  }
}

void GridEsdfMap::computeStaticEsdf() {
  bool any_obs = false;
  for (uint8_t c : static_occ_) {
    if (c != 0) {
      any_obs = true;
      break;
    }
  }
  computeEsdf2d(static_w_, static_h_, static_res_, static_occ_, any_obs, static_dist_);
}

void GridEsdfMap::computeLocalEsdfFromOccupancy(bool any_obs) {
  computeEsdf2d(local_w_, local_h_, local_res_, local_occ_, any_obs, local_dist_);
}

void GridEsdfMap::updateLocalScanPoints(const Eigen::Vector2d& center_world,
                                        const std::vector<Eigen::Vector2d>& obstacles_world,
                                        double half_size_m,
                                        double resolution_m) {
  const double res = std::max(0.02, resolution_m);
  const int size = std::max(8, static_cast<int>(std::ceil((2.0 * half_size_m) / res)));
  // 对齐到世界分辨率网格，避免帧间亚像素抖动
  const double ox = std::floor((center_world.x() - half_size_m) / res) * res;
  const double oy = std::floor((center_world.y() - half_size_m) / res) * res;

  local_w_ = size;
  local_h_ = size;
  local_res_ = res;
  local_origin_x_ = ox;
  local_origin_y_ = oy;

  const size_t total = static_cast<size_t>(size) * static_cast<size_t>(size);
  local_occ_.assign(total, 0);

  bool any_obs = false;
  for (const auto& pt : obstacles_world) {
    if (!pt.allFinite()) continue;
    const int ix = static_cast<int>(std::floor((pt.x() - ox) / res));
    const int iy = static_cast<int>(std::floor((pt.y() - oy) / res));
    if (ix >= 0 && ix < size && iy >= 0 && iy < size) {
      local_occ_[static_cast<size_t>(iy) * size + ix] = 1;
      any_obs = true;
    }
  }

  computeLocalEsdfFromOccupancy(any_obs);
}

void GridEsdfMap::updateLocalScanPointsWithMemory(
    const Eigen::Vector2d& center_world,
    const Eigen::Vector2d& sensor_world,
    const std::vector<Eigen::Vector2d>& obstacles_world,
    const std::vector<Eigen::Vector2d>& free_ray_ends_world,
    double now_sec,
    double memory_sec,
    double half_size_m,
    double resolution_m) {
  if (memory_sec <= 0.0) {
    mem_obstacles_.clear();
    updateLocalScanPoints(center_world, obstacles_world, half_size_m, resolution_m);
    return;
  }

  const double res = std::max(0.02, resolution_m);
  if (std::abs(mem_res_ - res) > 1e-6) {
    mem_obstacles_.clear();
    mem_res_ = res;
  }

  const int size = std::max(8, static_cast<int>(std::ceil((2.0 * half_size_m) / res)));
  const int32_t origin_gx = static_cast<int32_t>(std::floor((center_world.x() - half_size_m) / res));
  const int32_t origin_gy = static_cast<int32_t>(std::floor((center_world.y() - half_size_m) / res));
  const double ox = static_cast<double>(origin_gx) * res;
  const double oy = static_cast<double>(origin_gy) * res;

  local_w_ = size;
  local_h_ = size;
  local_res_ = res;
  local_origin_x_ = ox;
  local_origin_y_ = oy;

  // 1. 仅沿本帧「实测有限射线」清除历史记忆（Mid-70 侧方/后方盲区无有效回波，绝不被误清）
  if (!mem_obstacles_.empty() && sensor_world.allFinite()) {
    const double step = 0.75 * res;
    const double start_clear = 0.15;
    for (const auto& end_pt : free_ray_ends_world) {
      if (!end_pt.allFinite()) continue;
      const Eigen::Vector2d diff = end_pt - sensor_world;
      const double len = diff.norm();
      if (len <= start_clear) continue;
      const Eigen::Vector2d dir = diff / len;
      int64_t prev_key = 0;
      bool has_prev = false;
      for (double s = start_clear; s <= len; s += step) {
        const double px = sensor_world.x() + dir.x() * s;
        const double py = sensor_world.y() + dir.y() * s;
        const int32_t gx = static_cast<int32_t>(std::floor(px / res));
        const int32_t gy = static_cast<int32_t>(std::floor(py / res));
        const int64_t key = packWorldCell(gx, gy);
        if (has_prev && key == prev_key) continue;
        prev_key = key;
        has_prev = true;
        mem_obstacles_.erase(key);
        const int32_t cgx = static_cast<int32_t>(std::floor(px / kClearedCellRes));
        const int32_t cgy = static_cast<int32_t>(std::floor(py / kClearedCellRes));
        live_cleared_cells_[packWorldCell(cgx, cgy)] = now_sec;
      }
    }
  }

  // 2. 写入/刷新本帧实测障碍点（命中障碍的格同步移出实测空闲表）
  for (const auto& pt : obstacles_world) {
    if (!pt.allFinite()) continue;
    const int32_t gx = static_cast<int32_t>(std::floor(pt.x() / res));
    const int32_t gy = static_cast<int32_t>(std::floor(pt.y() / res));
    mem_obstacles_[packWorldCell(gx, gy)] = now_sec;
    const int32_t cgx = static_cast<int32_t>(std::floor(pt.x() / kClearedCellRes));
    const int32_t cgy = static_cast<int32_t>(std::floor(pt.y() / kClearedCellRes));
    live_cleared_cells_.erase(packWorldCell(cgx, cgy));
  }

  // 2.5 清理过期的实测空闲格（保留 memory_sec + 4s，避免内存增长）
  const double clear_ttl = std::max(memory_sec + 4.0, 12.0);
  for (auto it = live_cleared_cells_.begin(); it != live_cleared_cells_.end();) {
    const double age = now_sec - it->second;
    if (age > clear_ttl || age < -1.0) {
      it = live_cleared_cells_.erase(it);
      continue;
    }
    ++it;
  }

  // 3. 按 TTL 与局部保留窗口裁剪，并将存活记忆障碍投影到 local_occ_
  const size_t total = static_cast<size_t>(size) * static_cast<size_t>(size);
  local_occ_.assign(total, 0);
  const double keep_half = half_size_m + 1.0;
  bool any_obs = false;

  for (auto it = mem_obstacles_.begin(); it != mem_obstacles_.end();) {
    const double age = now_sec - it->second;
    if (age > memory_sec || age < -1.0) {
      it = mem_obstacles_.erase(it);
      continue;
    }
    int32_t gx = 0, gy = 0;
    unpackWorldCell(it->first, gx, gy);
    const double wx = (static_cast<double>(gx) + 0.5) * res;
    const double wy = (static_cast<double>(gy) + 0.5) * res;
    if (std::abs(wx - center_world.x()) > keep_half ||
        std::abs(wy - center_world.y()) > keep_half) {
      it = mem_obstacles_.erase(it);
      continue;
    }
    const int ix = gx - origin_gx;
    const int iy = gy - origin_gy;
    if (ix >= 0 && ix < size && iy >= 0 && iy < size) {
      local_occ_[static_cast<size_t>(iy) * size + ix] = 1;
      any_obs = true;
    }
    ++it;
  }

  computeLocalEsdfFromOccupancy(any_obs);
}

double GridEsdfMap::sampleStaticCell(int ix, int iy) const {
  ix = std::clamp(ix, 0, static_w_ - 1);
  iy = std::clamp(iy, 0, static_h_ - 1);
  return static_dist_[static_cast<size_t>(iy) * static_w_ + ix];
}

double GridEsdfMap::queryStaticDistance(double wx, double wy) const {
  if (!hasStaticEsdf()) return default_outside_dist_;
  const double gx = (wx - static_origin_x_) / static_res_ - 0.5;
  const double gy = (wy - static_origin_y_) / static_res_ - 0.5;
  if (gx < -0.5 || gx > static_cast<double>(static_w_) - 0.5 ||
      gy < -0.5 || gy > static_cast<double>(static_h_) - 0.5) {
    return default_outside_dist_;
  }
  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  const double tx = std::clamp(gx - static_cast<double>(x0), 0.0, 1.0);
  const double ty = std::clamp(gy - static_cast<double>(y0), 0.0, 1.0);

  const double d00 = sampleStaticCell(x0, y0);
  const double d10 = sampleStaticCell(x0 + 1, y0);
  const double d01 = sampleStaticCell(x0, y0 + 1);
  const double d11 = sampleStaticCell(x0 + 1, y0 + 1);

  const double d0 = d00 * (1.0 - tx) + d10 * tx;
  const double d1 = d01 * (1.0 - tx) + d11 * tx;
  return d0 * (1.0 - ty) + d1 * ty;
}

void GridEsdfMap::queryStaticDistanceAndGrad(double wx, double wy, double& dist,
                                             Eigen::Vector2d& grad) const {
  if (!hasStaticEsdf()) {
    dist = default_outside_dist_;
    grad.setZero();
    return;
  }
  const double gx = (wx - static_origin_x_) / static_res_ - 0.5;
  const double gy = (wy - static_origin_y_) / static_res_ - 0.5;
  if (gx < 0.0 || gx >= static_cast<double>(static_w_ - 1) ||
      gy < 0.0 || gy >= static_cast<double>(static_h_ - 1)) {
    dist = queryStaticDistance(wx, wy);
    grad.setZero();
    return;
  }

  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  const double tx = gx - static_cast<double>(x0);
  const double ty = gy - static_cast<double>(y0);

  const double d00 = sampleStaticCell(x0, y0);
  const double d10 = sampleStaticCell(x0 + 1, y0);
  const double d01 = sampleStaticCell(x0, y0 + 1);
  const double d11 = sampleStaticCell(x0 + 1, y0 + 1);

  const double d0 = d00 * (1.0 - tx) + d10 * tx;
  const double d1 = d01 * (1.0 - tx) + d11 * tx;
  dist = d0 * (1.0 - ty) + d1 * ty;

  const double inv_res = 1.0 / static_res_;
  grad.x() = ((d10 - d00) * (1.0 - ty) + (d11 - d01) * ty) * inv_res;
  grad.y() = ((d01 - d00) * (1.0 - tx) + (d11 - d10) * tx) * inv_res;
}

double GridEsdfMap::sampleLocalCell(int ix, int iy) const {
  ix = std::clamp(ix, 0, local_w_ - 1);
  iy = std::clamp(iy, 0, local_h_ - 1);
  return local_dist_[static_cast<size_t>(iy) * local_w_ + ix];
}

double GridEsdfMap::queryDistance(double wx, double wy) const {
  if (!hasLocalEsdf()) return default_outside_dist_;
  const double gx = (wx - local_origin_x_) / local_res_ - 0.5;
  const double gy = (wy - local_origin_y_) / local_res_ - 0.5;
  if (gx < -0.5 || gx > static_cast<double>(local_w_) - 0.5 ||
      gy < -0.5 || gy > static_cast<double>(local_h_) - 0.5) {
    return default_outside_dist_;
  }
  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  const double tx = std::clamp(gx - static_cast<double>(x0), 0.0, 1.0);
  const double ty = std::clamp(gy - static_cast<double>(y0), 0.0, 1.0);

  const double d00 = sampleLocalCell(x0, y0);
  const double d10 = sampleLocalCell(x0 + 1, y0);
  const double d01 = sampleLocalCell(x0, y0 + 1);
  const double d11 = sampleLocalCell(x0 + 1, y0 + 1);

  const double d0 = d00 * (1.0 - tx) + d10 * tx;
  const double d1 = d01 * (1.0 - tx) + d11 * tx;
  return d0 * (1.0 - ty) + d1 * ty;
}

void GridEsdfMap::queryDistanceAndGrad(double wx, double wy, double& dist,
                                       Eigen::Vector2d& grad) const {
  if (!hasLocalEsdf()) {
    dist = default_outside_dist_;
    grad.setZero();
    return;
  }
  const double gx = (wx - local_origin_x_) / local_res_ - 0.5;
  const double gy = (wy - local_origin_y_) / local_res_ - 0.5;
  if (gx < 0.0 || gx >= static_cast<double>(local_w_ - 1) ||
      gy < 0.0 || gy >= static_cast<double>(local_h_ - 1)) {
    dist = queryDistance(wx, wy);
    grad.setZero();
    return;
  }

  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  const double tx = gx - static_cast<double>(x0);
  const double ty = gy - static_cast<double>(y0);

  const double d00 = sampleLocalCell(x0, y0);
  const double d10 = sampleLocalCell(x0 + 1, y0);
  const double d01 = sampleLocalCell(x0, y0 + 1);
  const double d11 = sampleLocalCell(x0 + 1, y0 + 1);

  const double d0 = d00 * (1.0 - tx) + d10 * tx;
  const double d1 = d01 * (1.0 - tx) + d11 * tx;
  dist = d0 * (1.0 - ty) + d1 * ty;

  const double inv_res = 1.0 / local_res_;
  grad.x() = ((d10 - d00) * (1.0 - ty) + (d11 - d01) * ty) * inv_res;
  grad.y() = ((d01 - d00) * (1.0 - tx) + (d11 - d10) * tx) * inv_res;
}

}  // namespace robot_planner_mpc
