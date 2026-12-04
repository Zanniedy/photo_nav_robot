#include "zhao_lio_backend/backend.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdarg>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include "zhao_lio/io.h"
#include "zhao_lio_backend/chi2.h"
#include "zhao_lio_backend/map_io.h"

namespace zhao_lio_backend {

struct Backend::Keyframe {
  int id = 0;
  double time = 0.0;
  int session = 0;
  Pose T_odom = Pose::Identity();
  Pose T_map = Pose::Identity();
  std::vector<Eigen::Vector3f> cloud;        // body frame (0.25m for ICP & ScanContext)
  std::vector<Eigen::Vector3f> dense_cloud;  // body frame (0.05m transient buffer for local PCD/PGM update)
  Eigen::Vector3d up_body = Eigen::Vector3d::UnitZ();  // gravity up in the body frame (front-end estimate)
  ScanContext sc;
};

struct Backend::LocalMapUpdater {
  static constexpr float kLeaf3d = 0.10f;
  static constexpr int64_t kOff3d = int64_t(1) << 20;
  static constexpr uint64_t kMask3d = (uint64_t(1) << 21) - 1;

  struct VoxEntry {
    Eigen::Vector3f pt = Eigen::Vector3f::Zero();
    int8_t score = 0;
    bool in_prior = false;
  };

  std::filesystem::path map_dir;
  std::unordered_map<uint64_t, VoxEntry> voxels_3d;
  bool dirty_3d = false;
  int cleared_3d_since_rebuild = 0;

  bool has_pgm = false;
  std::filesystem::path pgm_path;
  int pgm_w = 0;
  int pgm_h = 0;
  double pgm_res = 0.05;
  double pgm_ox = 0.0;
  double pgm_oy = 0.0;
  std::vector<int8_t> pgm_lo;
  std::vector<uint8_t> pgm_known;
  bool dirty_pgm = false;

  std::chrono::steady_clock::time_point last_save_tp = std::chrono::steady_clock::now();

  static uint64_t key3d(int64_t ix, int64_t iy, int64_t iz) {
    return ((static_cast<uint64_t>(ix + kOff3d) & kMask3d) << 42) |
           ((static_cast<uint64_t>(iy + kOff3d) & kMask3d) << 21) |
           (static_cast<uint64_t>(iz + kOff3d) & kMask3d);
  }

  static uint64_t key3d_pt(const Eigen::Vector3f& p) {
    constexpr float inv = 1.0f / kLeaf3d;
    return key3d(static_cast<int64_t>(std::floor(p.x() * inv)),
                 static_cast<int64_t>(std::floor(p.y() * inv)),
                 static_cast<int64_t>(std::floor(p.z() * inv)));
  }

  static uint64_t key2d(int32_t ix, int32_t iy) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(iy));
  }

  void init_3d(const std::vector<Eigen::Vector3f>& initial_pts) {
    voxels_3d.clear();
    const std::vector<Eigen::Vector3f> filtered = voxel_filter(initial_pts, kLeaf3d);
    voxels_3d.reserve(filtered.size() * 2 + 1024);
    for (const auto& p : filtered) {
      voxels_3d[key3d_pt(p)] = VoxEntry{p, 5, true};
    }
    dirty_3d = false;
    cleared_3d_since_rebuild = 0;
  }

  bool try_load_pgm(const std::filesystem::path& dir) {
    has_pgm = false;
    const auto yaml_file = dir / "map.yaml";
    if (!std::filesystem::is_regular_file(yaml_file)) return false;
    std::ifstream yf(yaml_file);
    if (!yf) return false;

    std::string image_rel = "map.pgm";
    double res = 0.05;
    std::vector<double> origin_vals;
    bool reading_origin_list = false;
    std::string line;
    while (std::getline(yf, line)) {
      const auto hash_pos = line.find('#');
      if (hash_pos != std::string::npos) line.erase(hash_pos);
      auto trim = [](std::string s) {
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
        return s;
      };
      std::string t = trim(line);
      if (t.empty()) continue;
      if (reading_origin_list && t[0] == '-') {
        std::string num_str = trim(t.substr(1));
        try { origin_vals.push_back(std::stod(num_str)); } catch (...) {}
        if (origin_vals.size() >= 3) reading_origin_list = false;
        continue;
      }
      reading_origin_list = false;
      const auto colon = t.find(':');
      if (colon == std::string::npos) continue;
      const std::string key = trim(t.substr(0, colon));
      std::string val = trim(t.substr(colon + 1));
      if (key == "image" && !val.empty()) {
        if ((val.front() == '"' && val.back() == '"') || (val.front() == '\'' && val.back() == '\'')) {
          val = val.substr(1, val.size() - 2);
        }
        image_rel = val;
      } else if (key == "resolution" && !val.empty()) {
        try { res = std::stod(val); } catch (...) {}
      } else if (key == "origin") {
        if (val.empty()) {
          reading_origin_list = true;
        } else {
          for (char& c : val) {
            if (c == '[' || c == ']' || c == ',') c = ' ';
          }
          std::istringstream os(val);
          double v = 0.0;
          while (os >> v) origin_vals.push_back(v);
        }
      }
    }
    if (res <= 1e-4 || origin_vals.size() < 2) return false;

    const auto ppath = dir / image_rel;
    std::ifstream pf(ppath, std::ios::binary);
    if (!pf) return false;
    std::vector<char> raw((std::istreambuf_iterator<char>(pf)), std::istreambuf_iterator<char>());
    std::size_t idx = 0;
    std::vector<std::string> tokens;
    while (tokens.size() < 4 && idx < raw.size()) {
      while (idx < raw.size() && std::isspace(static_cast<unsigned char>(raw[idx]))) ++idx;
      if (idx < raw.size() && raw[idx] == '#') {
        while (idx < raw.size() && raw[idx] != '\n') ++idx;
        continue;
      }
      const std::size_t start = idx;
      while (idx < raw.size() && !std::isspace(static_cast<unsigned char>(raw[idx]))) ++idx;
      if (start < idx) tokens.emplace_back(raw.data() + start, idx - start);
    }
    if (tokens.size() < 4 || tokens[0] != "P5") return false;
    const int w = std::stoi(tokens[1]);
    const int h = std::stoi(tokens[2]);
    if (w <= 0 || h <= 0) return false;
    ++idx;  // single whitespace delimiter after maxval
    const std::size_t expected = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    if (idx + expected > raw.size()) return false;

    pgm_path = ppath;
    pgm_w = w;
    pgm_h = h;
    pgm_res = res;
    pgm_ox = origin_vals[0];
    pgm_oy = origin_vals[1];
    pgm_lo.assign(expected, 0);
    pgm_known.assign(expected, 0);

    const auto* bytes = reinterpret_cast<const uint8_t*>(raw.data() + idx);
    for (int row = 0; row < h; ++row) {
      const int img_row = h - 1 - row;
      for (int col = 0; col < w; ++col) {
        const uint8_t px = bytes[static_cast<std::size_t>(img_row) * w + col];
        const std::size_t k = static_cast<std::size_t>(row) * w + col;
        if (px <= 90) {
          pgm_lo[k] = 5;
          pgm_known[k] = 1;
        } else if (px >= 230) {
          pgm_lo[k] = -2;
          pgm_known[k] = 1;
        }
      }
    }
    has_pgm = true;
    dirty_pgm = false;
    return true;
  }

  std::vector<Eigen::Vector3f> export_confirmed_3d() const {
    std::vector<Eigen::Vector3f> out;
    out.reserve(voxels_3d.size());
    for (const auto& kv : voxels_3d) {
      if (kv.second.score >= 3) out.push_back(kv.second.pt);
    }
    return out;
  }

  bool flush_to_disk(double save_interval_s, bool force) {
    if (!dirty_3d && !dirty_pgm) return false;
    const auto now = std::chrono::steady_clock::now();
    if (!force && save_interval_s > 0.0) {
      const double elapsed = std::chrono::duration<double>(now - last_save_tp).count();
      if (elapsed < save_interval_s) return false;
    }
    bool wrote_any = false;
    if (dirty_3d && !map_dir.empty()) {
      const auto tmp_pcd = map_dir / ".map.pcd.tmp";
      const auto dst_pcd = map_dir / "map.pcd";
      if (zhao_lio::write_pcd(tmp_pcd.string(), export_confirmed_3d())) {
        std::error_code ec;
        std::filesystem::rename(tmp_pcd, dst_pcd, ec);
        if (!ec) {
          dirty_3d = false;
          wrote_any = true;
        }
      }
    }
    if (dirty_pgm && has_pgm && !pgm_path.empty()) {
      const auto tmp_pgm = pgm_path.parent_path() / (".tmp_" + pgm_path.filename().string());
      std::ofstream out(tmp_pgm, std::ios::binary);
      if (out) {
        out << "P5\n" << pgm_w << ' ' << pgm_h << "\n255\n";
        std::vector<uint8_t> img(static_cast<std::size_t>(pgm_w) * pgm_h, 205);
        for (int row = 0; row < pgm_h; ++row) {
          const int img_row = pgm_h - 1 - row;
          for (int col = 0; col < pgm_w; ++col) {
            const std::size_t k = static_cast<std::size_t>(row) * pgm_w + col;
            if (!pgm_known[k]) {
              img[static_cast<std::size_t>(img_row) * pgm_w + col] = 205;
            } else if (pgm_lo[k] >= 3) {
              img[static_cast<std::size_t>(img_row) * pgm_w + col] = 0;
            } else {
              img[static_cast<std::size_t>(img_row) * pgm_w + col] = 254;
            }
          }
        }
        out.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
        out.close();
        if (out) {
          std::error_code ec;
          std::filesystem::rename(tmp_pgm, pgm_path, ec);
          if (!ec) {
            dirty_pgm = false;
            wrote_any = true;
          }
        }
      }
    }
    if (wrote_any) last_save_tp = now;
    return wrote_any;
  }
};

namespace {
// Rotation taking body coordinates to a gravity-leveled frame with the same origin (minimal rotation).
Eigen::Matrix3d leveling(const Eigen::Vector3d& up_body) {
  return Eigen::Quaterniond::FromTwoVectors(up_body, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}
}  // namespace

const char* to_string(State s) {
  switch (s) {
    case State::kInitializing: return "INITIALIZING";
    case State::kNormal: return "NORMAL";
    case State::kObsDegraded: return "OBS_DEGRADED";
    case State::kSuspect: return "SUSPECT";
    case State::kLost: return "LOST";
  }
  return "?";
}

Mode parse_mode(const std::string& s) {
  if (s == "mapping") return Mode::kMapping;
  if (s == "localization") return Mode::kLocalization;
  throw std::invalid_argument("unknown backend mode: " + s + " (mapping | localization)");
}

namespace {

std::vector<Eigen::Vector3f> transform(const std::vector<Eigen::Vector3f>& pts, const Pose& T) {
  const Eigen::Matrix3f R = T.linear().cast<float>();
  const Eigen::Vector3f t = T.translation().cast<float>();
  std::vector<Eigen::Vector3f> out(pts.size());
  for (std::size_t k = 0; k < pts.size(); ++k) out[k] = R * pts[k] + t;
  return out;
}

double rot_angle(const Pose& T) { return so3_log(T.linear()).norm(); }

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return buf;
}

}  // namespace

Backend::Backend(const BackendParams& p) : p_(p), sc_db_(p.sc), manual_pose_pending_(p.has_initial_pose) {}
Backend::~Backend() { flush_local_map_updates(true); }

void Backend::flush_local_map_updates(bool force) {
  if (map_updater_ && map_updater_->flush_to_disk(p_.map_update_save_interval, force)) {
    log("[局部地图更新] 已将最新局部三维点云 (map.pcd) 与二维栅格 (map.pgm) 原子落盘");
  }
}

void Backend::set_initial_pose(const Pose& T_map_odom) {
  T_map_odom_ = normalized(T_map_odom);
  p_.initial_pose = T_map_odom_;
  p_.has_initial_pose = true;
  has_manual_body_pose_ = false;
  state_ = State::kInitializing;
  conflicts_ = 0;
  reloc_failures_ = 0;
  waiting_reset_ = false;
  ever_trusted_ = false;
  has_anchored_z_ = false;
  first_kf_pending_ = true;
  manual_pose_pending_ = true;
  auto_reloc_streak_ = 0;
  recent_.clear();
  graph_.clear();
  last_time_ = -1.0;
  log("[重定位] 已接收外部初始位姿种子 (/initialpose 或 Home 点)，正在结合实时三维点云进行精配准校验...");
}

void Backend::set_initial_body_pose(const Pose& T_map_body) {
  manual_T_map_body_ = normalized(T_map_body);
  has_manual_body_pose_ = true;
  p_.has_initial_pose = true;
  const bool need_frontend_reset =
      session_ >= 0 && !waiting_reset_ &&
      (ever_trusted_ || state_ != State::kInitializing ||
       last_T_odom_body_.translation().norm() > 0.3 || rot_angle(last_T_odom_body_) > 0.2);
  state_ = State::kInitializing;
  conflicts_ = 0;
  reloc_failures_ = 0;
  ever_trusted_ = false;
  has_anchored_z_ = false;
  first_kf_pending_ = true;
  manual_pose_pending_ = true;
  auto_reloc_streak_ = 0;
  recent_.clear();
  graph_.clear();
  last_time_ = -1.0;
  if (need_frontend_reset) {
    waiting_reset_ = true;
    ++stats_.frontend_resets;
    if (reset_cb_) reset_cb_();
    log("[重定位] 已接收人工初始位姿，已先重置前端里程计清空漂移状态，等待新点云精配准校验...");
  } else {
    waiting_reset_ = false;
    log("[重定位] 已接收人工/Home初始位姿 (map系)，等待实时点云精配准校验...");
  }
}

void Backend::log(const std::string& msg) const {
  if (log_cb_) log_cb_(msg);
  else std::fprintf(stderr, "[三维定位后端] %s\n", msg.c_str());
}

void Backend::set_state(State s, const std::string& why) {
  if (s == state_) return;
  log(fmt("[状态切换] %s -> %s：%s", to_string(state_), to_string(s), why.c_str()));
  state_ = s;
}

BackendOutput Backend::push(double time, const Pose& T_odom_body, const std::vector<Eigen::Vector3f>& points_odom,
                            int session, const Eigen::Vector3d& up_odom) {
  const auto t0 = std::chrono::steady_clock::now();
  BackendOutput out;
  if (session != session_) {
    if (session_ >= 0) {
      // Bridge the new odometry frame assuming the robot did not move during the restart.
      T_map_odom_ = last_T_map_body_ * T_odom_body.inverse();
      if (state_ != State::kInitializing) set_state(State::kLost, "前端里程计会话重启");
    }
    session_ = session;
    waiting_reset_ = false;
    first_kf_pending_ = true;
    auto_reloc_streak_ = 0;
    recent_.clear();
    last_time_ = -1.0;
  }

  if (!waiting_reset_ && last_time_ > 0 && time > last_time_) {
    const double dt = time - last_time_;
    const double v = (T_odom_body.translation() - last_T_odom_body_.translation()).norm() / dt;
    if (v > p_.max_speed) {
      set_state(State::kLost, fmt("前端里程计速度异常 (%.1f m/s > %.1f m/s)，判定发散并触发重置", v, p_.max_speed));
      graph_.clear();
      waiting_reset_ = true;
      ++stats_.frontend_resets;
      if (reset_cb_) reset_cb_();
    } else if (p_.mode == Mode::kLocalization && (state_ == State::kNormal || state_ == State::kObsDegraded)) {
      const Pose T_cur_map = T_map_odom_ * T_odom_body;
      const double vz = (dt > 0.01 && dt < 1.0)
                            ? std::abs(T_cur_map.translation().z() - last_T_map_body_.translation().z()) / dt
                            : 0.0;
      const double dz_anchor = has_anchored_z_ ? std::abs(T_cur_map.translation().z() - anchored_z_) : 0.0;
      const Eigen::Vector3d up_body =
          up_odom.norm() > 1e-6 ? Eigen::Vector3d(T_odom_body.linear().transpose() * up_odom.normalized())
                                : Eigen::Vector3d::UnitZ();
      const double up_map_z = (T_cur_map.linear() * up_body).z();
      constexpr double kMaxTrackTiltCos = 0.906307787;  // cos(25 deg)
      if (vz > 1.5 || dz_anchor > 0.75 || up_map_z < kMaxTrackTiltCos) {
        const double tilt_deg = std::acos(std::clamp(up_map_z, -1.0, 1.0)) * 180.0 / M_PI;
        set_state(State::kLost,
                  fmt("检测到定位异常起飞 (|vz|=%.2fm/s, |dz|=%.2fm, 倾角=%.1f°)，立即拦截并重置前端",
                      vz, dz_anchor, tilt_deg));
        graph_.clear();
        waiting_reset_ = true;
        ++stats_.frontend_resets;
        if (reset_cb_) reset_cb_();
      }
    }
  }
  last_time_ = time;
  last_T_odom_body_ = T_odom_body;

  if (!waiting_reset_) {
    recent_.push_back(points_odom);
    while (static_cast<int>(recent_.size()) > p_.kf_accum_frames) recent_.erase(recent_.begin());
    // A single scan is too sparse to relocalize on, so the first keyframe of a session merges
    // kf_accum_frames scans.
    const bool first_ready = first_kf_pending_ && static_cast<int>(recent_.size()) >= p_.kf_accum_frames;
    if (first_ready || (!first_kf_pending_ && is_keyframe(time, T_odom_body, session))) {
      first_kf_pending_ = false;
      make_keyframe(time, T_odom_body, session, up_odom);
      out.keyframe = true;
    }
    if (!kfs_.empty() && kfs_.back()->session == session)
      frames_.push_back({time, kfs_.back()->id, kfs_.back()->T_odom.inverse() * T_odom_body});
  }

  out.T_map_odom = T_map_odom_;
  out.T_map_body = T_map_odom_ * T_odom_body;
  out.state = state_;
  out.trusted = state_ == State::kNormal || state_ == State::kObsDegraded;
  if (out.trusted) { last_T_map_body_ = out.T_map_body; ever_trusted_ = true; }
  else if (!ever_trusted_) last_T_map_body_ = out.T_map_body;
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  stats_.total_ms += ms;
  stats_.max_ms = std::max(stats_.max_ms, ms);
  return out;
}

bool Backend::is_keyframe(double time, const Pose& T_odom_body, int session) const {
  if (kfs_.empty() || kfs_.back()->session != session) return true;
  const Keyframe& last = *kfs_.back();
  if ((state_ == State::kInitializing || state_ == State::kSuspect || state_ == State::kLost) &&
      static_cast<int>(recent_.size()) >= p_.kf_accum_frames &&
      time - last.time >= std::min(p_.kf_time, 1.0)) {
    return true;
  }
  const Pose d = last.T_odom.inverse() * T_odom_body;
  const double dist = d.translation().norm();
  if (dist >= p_.kf_dist) return true;
  if (rot_angle(d) >= p_.kf_angle_deg * M_PI / 180.0) return true;
  return dist > 0.1 && time - last.time >= p_.kf_time;
}

void Backend::make_keyframe(double time, const Pose& T_odom_body, int session, const Eigen::Vector3d& up_odom) {
  auto kf = std::make_unique<Keyframe>();
  kf->id = static_cast<int>(kfs_.size());
  kf->time = time;
  kf->session = session;
  kf->T_odom = T_odom_body;
  kf->T_map = T_map_odom_ * T_odom_body;
  const Pose body_from_odom = T_odom_body.inverse();
  std::vector<Eigen::Vector3f> merged;
  for (const auto& scan : recent_) {
    const std::vector<Eigen::Vector3f> b = transform(scan, body_from_odom);
    merged.insert(merged.end(), b.begin(), b.end());
  }
  kf->cloud = voxel_filter(merged, p_.kf_voxel);
  if (p_.mode == Mode::kLocalization && p_.local_map_update_enabled) {
    kf->dense_cloud = voxel_filter(merged, 0.05f);
  }
  kf->up_body = (T_odom_body.linear().transpose() * up_odom).normalized();
  Pose level = Pose::Identity();
  level.linear() = leveling(kf->up_body);
  kf->sc = ScanContext::make(transform(kf->cloud, level), p_.sc);
  const bool new_session = kfs_.empty() || kfs_.back()->session != session;
  kfs_.push_back(std::move(kf));
  ++stats_.keyframes;
  Keyframe& cur = *kfs_.back();
  if (p_.mode == Mode::kMapping) handle_mapping(cur, new_session);
  else handle_localization(cur, new_session);
  cur.dense_cloud.clear();
  cur.dense_cloud.shrink_to_fit();
  recent_.clear();
}

void Backend::add_odometry_factor(const Keyframe& prev, const Keyframe& cur) {
  const Pose z = prev.T_odom.inverse() * cur.T_odom;
  const double d = z.translation().norm();
  const double st = p_.odom_sigma_t + p_.odom_sigma_t_per_m * d;
  const double sr = p_.odom_sigma_r + p_.odom_sigma_r_per_m * d + p_.odom_sigma_r_per_rad * rot_angle(z);
  Vec6 s;
  s << st, st, st, sr, sr, sr;
  graph_.add_between(prev.id, cur.id, z, sqrt_info_from_sigmas(s));
}

void Backend::add_gravity_factor(const Keyframe& kf) {
  if (p_.gravity_sigma > 0) graph_.add_gravity(kf.id, kf.up_body, p_.gravity_sigma);
}

std::vector<Eigen::Vector3f> Backend::registration_source(const Keyframe& kf) const {
  const std::size_t n = kf.cloud.size();
  if (static_cast<int>(n) <= p_.reg_max_points) return kf.cloud;
  std::vector<Eigen::Vector3f> out;
  out.reserve(p_.reg_max_points);
  const double step = static_cast<double>(n) / p_.reg_max_points;
  for (int k = 0; k < p_.reg_max_points; ++k) out.push_back(kf.cloud[static_cast<std::size_t>(k * step)]);
  return out;
}

// SC compares leveled frames L = leveling(up) * body. With a gravity-aligned map, R_map_Lc is a pure
// yaw; the match gives R_Lc_Lq = Rz(yaw), so R_map_q = R_map_Lc * Rz(yaw) * leveling(up_q).
Pose Backend::leveled_pose_from_sc(const Pose& T_map_c, const Eigen::Vector3d& up_c, double yaw,
                                   const Keyframe& q) const {
  const double yaw_c = yaw_of(T_map_c.linear() * leveling(up_c).transpose());
  Pose T = Pose::Identity();
  T.linear() = rot_z(yaw_c) * rot_z(yaw) * leveling(q.up_body);
  T.translation() = T_map_c.translation();
  return T;
}

void Backend::optimize_and_update() {
  if (graph_.size() == 0) return;
  graph_.optimize(10);
  for (int id : graph_.ids()) kfs_[id]->T_map = graph_.pose(id);
  const Keyframe& last = *kfs_.back();
  if (state_ != State::kSuspect && graph_.has_node(last.id)) T_map_odom_ = normalized(last.T_map * last.T_odom.inverse());
}

// ---------------------------------------------------------------- mapping

void Backend::handle_mapping(Keyframe& kf, bool new_session) {
  graph_.add_node(kf.id, kf.T_map);
  add_gravity_factor(kf);
  if (!new_session) {
    add_odometry_factor(*kfs_[kf.id - 1], kf);
  } else if (kf.id == 0) {
    graph_.add_prior(kf.id, kf.T_map, sqrt_info_from_sigmas(Vec6::Constant(1e-4)));
    set_state(State::kNormal, "三维建图已启动");
  } else {
    // New odometry session: only a weak prior until a loop closure ties it to the old map.
    Vec6 s;
    s << 50, 50, 50, M_PI, M_PI, M_PI;
    graph_.add_prior(kf.id, kf.T_map, sqrt_info_from_sigmas(s));
  }
  sc_db_.add(kf.sc);
  if (p_.loop_enabled && kf.id - last_loop_kf_ > p_.loop_cooldown) try_loop(kf);
  optimize_and_update();
}

bool Backend::try_loop(Keyframe& kf) {
  auto old_enough = [&](int j) { return kf.time - kfs_[j]->time >= p_.loop_min_time_gap; };
  std::vector<std::pair<int, Pose>> cands;
  int prox = -1;
  double best = p_.loop_radius;
  for (int j = 0; j < kf.id; ++j) {
    if (!old_enough(j)) continue;
    const double d = (kfs_[j]->T_map.translation() - kf.T_map.translation()).norm();
    if (d < best) { best = d; prox = j; }
  }
  if (prox >= 0) cands.emplace_back(prox, kf.T_map);
  const ScMatch m = sc_db_.query(kf.sc, [&](int j) { return j < kf.id && old_enough(j); });
  if (m.index >= 0 && m.distance < p_.loop_sc_thr && m.index != prox)
    cands.emplace_back(m.index, leveled_pose_from_sc(kfs_[m.index]->T_map, kfs_[m.index]->up_body, m.yaw, kf));

  const std::vector<Eigen::Vector3f> src = registration_source(kf);
  for (const auto& [c, init] : cands) {
    ++stats_.loops_tried;
    std::vector<Eigen::Vector3f> sub;
    for (int i = std::max(0, c - p_.loop_submap_half); i <= std::min(kf.id - 1, c + p_.loop_submap_half); ++i) {
      if (!old_enough(i)) continue;
      const std::vector<Eigen::Vector3f> w = transform(kfs_[i]->cloud, kfs_[i]->T_map);
      sub.insert(sub.end(), w.begin(), w.end());
    }
    TargetMap target(p_.reg);
    target.build(sub);
    const RegistrationResult r = register_scan(target, src, init, p_.reg, true);
    if (!r.converged || r.rank < 6 || r.inlier_ratio < p_.min_inlier_ratio || r.rmse > p_.max_rmse) continue;
    const Pose z = kfs_[c]->T_map.inverse() * r.T;
    const Innovation inn = graph_.innovation_between(c, kf.id, z, r.sqrt_info);
    if (!inn.valid || inn.nis > chi2_quantile(inn.dof, p_.loop_nis_prob)) {
      ++stats_.loops_rejected_nis;
      log(fmt("loop %d-%d rejected: NIS %.1f/%d, inliers %.2f", c, kf.id, inn.nis, inn.dof, r.inlier_ratio));
      continue;
    }
    graph_.add_between(c, kf.id, z, r.sqrt_info, p_.huber);
    ++stats_.loops_accepted;
    last_loop_kf_ = kf.id;
    const Eigen::Quaterniond zq(z.linear());
    log(fmt("loop %d-%d accepted: NIS %.1f/%d, inliers %.2f, rmse %.3f, correction %.2f m, rank %d, z %.4f %.4f %.4f "
            "%.5f %.5f %.5f %.5f, t %.6f %.6f",
            c, kf.id, inn.nis, inn.dof, r.inlier_ratio, r.rmse, (r.T.translation() - kf.T_map.translation()).norm(),
            r.rank, z.translation().x(), z.translation().y(), z.translation().z(), zq.x(), zq.y(), zq.z(), zq.w(),
            kfs_[c]->time, kf.time));
    if (state_ == State::kLost) set_state(State::kNormal, "回环闭合至已有地图");
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- localization

void Backend::anchor_at(Keyframe& kf, const Pose& T_map_body, const SqrtInfo& L) {
  graph_.clear();
  graph_.add_node(kf.id, T_map_body);
  graph_.add_prior(kf.id, T_map_body, L);
  kf.T_map = T_map_body;
  T_map_odom_ = normalized(T_map_body * kf.T_odom.inverse());
  anchored_z_ = T_map_body.translation().z();
  has_anchored_z_ = true;
  conflicts_ = 0;
  reloc_failures_ = 0;
  manual_pose_pending_ = false;
  has_manual_body_pose_ = false;
  auto_reloc_streak_ = 0;
}

bool Backend::relocalize(Keyframe& kf, bool use_prediction) {
  const std::vector<Eigen::Vector3f> src = registration_source(kf);
  std::vector<Pose> inits;
  const bool local_manual_seed = use_prediction && manual_pose_pending_;
  // 若上一帧已通过远方全局初筛进入二次确认，直接走纯全局确认，避免先跑无效局部搜索清掉 streak
  bool local_history_seed = !local_manual_seed && use_prediction && ever_trusted_;
  if (local_history_seed && auto_reloc_streak_ > 0) {
    const Pose pending_body = pending_auto_T_map_odom_ * kf.T_odom;
    if ((pending_body.translation() - last_T_map_body_.translation()).head<2>().norm() > 3.5) {
      local_history_seed = false;
    }
  }
  double best_sc_dist = 1.0;

  // 计算先验地图关键帧的高程包络，用于拦截三维配准误把地板配到天花板/墙面的“飞天解”
  double map_z_min = -1e9, map_z_max = 1e9;
  if (!map_kf_poses_.empty()) {
    map_z_min = 1e9;
    map_z_max = -1e9;
    for (const auto& mp : map_kf_poses_) {
      map_z_min = std::min(map_z_min, mp.translation().z());
      map_z_max = std::max(map_z_max, mp.translation().z());
    }
  }

  Pose manual_base = Pose::Identity();
  Pose hist_base = Pose::Identity();
  if (local_manual_seed) {
    // 人工 /initialpose 或地图 Home 点：统一按当前重力做水平对齐，并按最近先验关键帧自动补齐楼层高程 Z
    if (has_manual_body_pose_) {
      manual_base = Pose::Identity();
      manual_base.translation() = manual_T_map_body_.translation();
      manual_base.linear() = rot_z(yaw_of(manual_T_map_body_.linear())) * leveling(kf.up_body);
      if (!map_kf_poses_.empty()) {
        double best_d2 = 64.0;  // 8m 内匹配最近楼层关键帧高程，抵抗大场景地图微倾导致的 Z 偏移
        for (const auto& mp : map_kf_poses_) {
          const double d2 = (mp.translation() - manual_base.translation()).head<2>().squaredNorm();
          if (d2 < best_d2) {
            best_d2 = d2;
            manual_base.translation().z() = mp.translation().z();
          }
        }
      }
    } else {
      const Pose raw = T_map_odom_ * kf.T_odom;
      manual_base = Pose::Identity();
      manual_base.translation() = raw.translation();
      manual_base.linear() = rot_z(yaw_of(raw.linear())) * leveling(kf.up_body);
    }
    for (double deg : {0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0, 60.0, -60.0}) {
      Pose T = manual_base;
      T.linear() = rot_z(deg * M_PI / 180.0) * manual_base.linear();
      inits.push_back(T);
    }
  } else if (local_history_seed) {
    // 第一层：基于最后可信历史位姿的纯局部邻域搜索（绝不混入远方 ScanContext 种子制造走廊假歧义；失败后自动降级全图全局检索）
    const Pose raw = (state_ == State::kLost) ? last_T_map_body_ : (T_map_odom_ * kf.T_odom);
    hist_base = Pose::Identity();
    hist_base.translation() = raw.translation();
    hist_base.linear() = rot_z(yaw_of(raw.linear())) * leveling(kf.up_body);
    const int steps = std::max(1, static_cast<int>(std::lround(360.0 / p_.reloc_yaw_step_deg)));
    for (int k = 0; k < steps; ++k) {
      const double off = (k % 2 ? 1 : -1) * ((k + 1) / 2) * 2 * M_PI / steps;
      Pose T = hist_base;
      T.linear() = rot_z(off) * hist_base.linear();
      inits.push_back(T);
    }
    if (auto_reloc_streak_ > 0) {
      inits.push_back(pending_auto_T_map_odom_ * kf.T_odom);
    }
  } else {
    // 第二层：纯全图 ScanContext 全局检索（用于上电无初值，或局部邻域搜索失败说明车已被推远/漂远）
    if (auto_reloc_streak_ > 0) {
      // 二次确认阶段：优先加入上一帧通过验证推算出的预测位姿
      inits.push_back(pending_auto_T_map_odom_ * kf.T_odom);
    }
    const auto sc_matches = sc_db_.query_k(kf.sc, p_.reloc_sc_candidates, [](int) { return true; });
    for (const ScMatch& m : sc_matches) {
      if (m.distance < best_sc_dist) best_sc_dist = m.distance;
      if (m.distance <= p_.reloc_sc_max_dist) {
        inits.push_back(leveled_pose_from_sc(map_kf_poses_[m.index], map_kf_up_[m.index], m.yaw, kf));
      }
    }
  }

  if (inits.empty()) {
    auto_reloc_streak_ = 0;
    log(fmt("[重定位] 关键帧 %d 全局描述子检索未达标：最佳 ScanContext 距离=%.3f (要求<=%.3f)，继续采样等待...",
            kf.id, best_sc_dist, p_.reloc_sc_max_dist));
    return false;
  }

  auto score_of = [](const RegistrationResult& r) {
    return 0.5 * r.inlier_ratio + 0.5 * r.map_overlap_ratio;
  };
  constexpr double kMaxRelocTiltCos = 0.951056516;  // cos(18 deg)
  auto pose_physically_valid = [&](const Pose& T) -> bool {
    // 地面底盘绝不可能倾斜超过 18° 或高程飞离楼层平面
    const double up_z = (T.linear() * kf.up_body).z();
    if (up_z < kMaxRelocTiltCos) return false;
    if (local_manual_seed) {
      const double dxy = (T.translation() - manual_base.translation()).head<2>().norm();
      const double dz = std::abs(T.translation().z() - manual_base.translation().z());
      if (dxy > 2.0 || dz > 0.80) return false;
    } else if (local_history_seed) {
      const double dxy = (T.translation() - last_T_map_body_.translation()).head<2>().norm();
      const double dz = std::abs(T.translation().z() - last_T_map_body_.translation().z());
      if (dxy > 3.0 || dz > 0.80) return false;
    } else if (!map_kf_poses_.empty()) {
      const double z = T.translation().z();
      if (z < map_z_min - 0.8 || z > map_z_max + 0.8) return false;
    }
    return true;
  };

  // 玻璃/栏杆区域非平面点占比高，导致纯 PCA 平面内点率常在 0.20~0.28，但三维地图重合率高达 0.80~0.91；
  // 人工种子以高重合率 + 足够立面约束 + 低 RMSE + 低倾角为主判据，不再误杀栏杆/玻璃区域
  const double rmse_limit = local_manual_seed ? std::min(p_.max_rmse, 0.095) : p_.reloc_max_rmse;
  const double min_inliers = local_manual_seed ? std::min(p_.min_inlier_ratio, 0.20) : p_.reloc_min_inlier_ratio;
  const double min_overlap = local_manual_seed ? p_.manual_min_map_overlap : p_.reloc_min_map_overlap;
  const double min_wall_ratio = local_manual_seed ? std::min(0.08, p_.reloc_min_wall_inlier_ratio)
                                                  : p_.reloc_min_wall_inlier_ratio;
  const int min_wall_pts = local_manual_seed ? std::min(45, p_.reloc_min_wall_inliers)
                                             : (local_history_seed ? std::min(55, p_.reloc_min_wall_inliers)
                                                                   : p_.reloc_min_wall_inliers);

  auto is_quality_ok = [&](const RegistrationResult& r) -> bool {
    return r.converged && r.rank >= 6 && pose_physically_valid(r.T) && r.inlier_ratio >= min_inliers &&
           r.map_overlap_ratio >= min_overlap && r.wall_inlier_ratio >= min_wall_ratio &&
           r.wall_inliers >= min_wall_pts && r.rmse <= rmse_limit;
  };

  RegistrationResult best, second;
  RegistrationResult raw_best;
  std::vector<RegistrationResult> local_qualified;
  for (const Pose& init : inits) {
    const RegistrationResult r = register_scan(*prior_map_, src, init, p_.reg, true);
    if (r.converged && score_of(r) > score_of(raw_best)) raw_best = r;
    if (!r.converged || r.rank < 6 || r.rmse > rmse_limit || !pose_physically_valid(r.T)) continue;
    if (local_history_seed && is_quality_ok(r)) {
      local_qualified.push_back(r);
    }
    if (score_of(r) > score_of(best)) {
      const bool same = (r.T.translation() - best.T.translation()).norm() < 1.0 &&
                        rot_angle(best.T.inverse() * r.T) < 0.2;
      if (!same && best.converged) second = best;
      best = r;
    } else if (score_of(r) > score_of(second)) {
      const bool same = (r.T.translation() - best.T.translation()).norm() < 1.0 &&
                        rot_angle(best.T.inverse() * r.T) < 0.2;
      if (!same) second = r;
    }
  }

  const bool quality_ok = is_quality_ok(best);

  if (!quality_ok) {
    const RegistrationResult& diag = best.converged ? best : raw_best;
    const double diag_tilt =
        diag.converged ? std::acos(std::clamp((diag.T.linear() * kf.up_body).z(), -1.0, 1.0)) * 180.0 / M_PI : 0.0;
    if (local_manual_seed) {
      // 若手标点附近已有中等以上重合率 (>=0.45)，说明车就在附近只是局部遮挡/抖动，严禁回退全局把车瞬移到 30m 外的相似走廊
      if (has_manual_body_pose_ && diag.map_overlap_ratio >= 0.45) {
        log(fmt("[重定位] 关键帧 %d (人工初值) 局部校验暂未达标（重合率=%.2f, 内点率=%.2f, 立面=%d点, "
                "RMSE=%.3fm, 倾角=%.1f°），保持手标初值下一帧重试（禁止全局乱跳）...",
                kf.id, diag.map_overlap_ratio, diag.inlier_ratio, diag.wall_inliers, diag.rmse, diag_tilt));
        return false;
      }
      manual_pose_pending_ = false;
      has_manual_body_pose_ = false;
      p_.has_initial_pose = false;
      log(fmt("[重定位] 关键帧 %d (人工/Home初值) 局部校验未达标（重合率=%.2f, 内点率=%.2f, 立面=%d点, "
              "RMSE=%.3fm, 倾角=%.1f°, 位置=(%.2f,%.2f,%.2f)），回退高门槛全局二次确认检索...",
              kf.id, diag.map_overlap_ratio, diag.inlier_ratio, diag.wall_inliers, diag.rmse, diag_tilt,
              diag.T.translation().x(), diag.T.translation().y(), diag.T.translation().z()));
      return relocalize(kf, false);
    }
    if (local_history_seed) {
      // 局部历史邻域 (3m) 未匹配达标（车可能已被推走或漂远）：保留二次确认状态并立即降级全图 ScanContext 全局检索
      log(fmt("[重定位] 关键帧 %d (历史局部邻域3m) 未达标（重合率=%.2f, 内点率=%.2f, 立面=%d点, "
              "RMSE=%.3fm），自动切换全图 ScanContext 全局检索...",
              kf.id, diag.map_overlap_ratio, diag.inlier_ratio, diag.wall_inliers, diag.rmse));
      return relocalize(kf, false);
    }
    auto_reloc_streak_ = 0;
    log(fmt("[重定位] 关键帧 %d (%s) 三维几何校验未通过（共评估 %zu 个候选）："
            "地图重合率=%.2f(需>=%.2f), 总内点率=%.2f(需>=%.2f), 立面内点=%.2f/%d点(需>=%.2f/%d点), "
            "RMSE=%.3fm(需<=%.3fm), 倾角=%.1f°, 可观自由度=%d/6, 最佳候选=(%.2f, %.2f, %.2f) 航向=%.1f°",
            kf.id, "自动全局", inits.size(), diag.map_overlap_ratio, min_overlap,
            diag.inlier_ratio, min_inliers, diag.wall_inlier_ratio, diag.wall_inliers, min_wall_ratio, min_wall_pts,
            diag.rmse, rmse_limit, diag_tilt, diag.rank, diag.T.translation().x(), diag.T.translation().y(),
            diag.T.translation().z(), yaw_of(diag.T.linear()) * 180.0 / M_PI));
    return false;
  }

  // 局部历史邻域恢复：在近优合格解集合内按离历史位姿 hist_base 的距离唯一消歧，彻底消除走廊原地对称假歧义
  bool fast_suspect_recover = false;
  if (local_history_seed) {
    const double top_score = score_of(best);
    auto prior_cost = [&](const Pose& T) {
      const double dxy = (T.translation() - hist_base.translation()).head<2>().norm();
      const double dyaw = std::abs(rot_angle(hist_base.inverse() * T));
      return dxy + 0.6 * dyaw;
    };
    double best_prior = prior_cost(best.T);
    for (const auto& cand : local_qualified) {
      if (score_of(cand) >= top_score - p_.reloc_ambiguity_margin) {
        const double pc = prior_cost(cand.T);
        if (pc < best_prior) {
          best_prior = pc;
          best = cand;
        }
      }
    }
    const double dxy_hist = (best.T.translation() - hist_base.translation()).head<2>().norm();
    const double dyaw_hist = std::abs(rot_angle(hist_base.inverse() * best.T));
    if (state_ == State::kSuspect && dxy_hist <= 1.2 && dyaw_hist <= 35.0 * M_PI / 180.0 &&
        best.map_overlap_ratio >= 0.80) {
      fast_suspect_recover = true;
    }
  }

  // 纯全局无先验搜索：检查走廊相似结构歧义；但若已进入二次确认且与上一帧待确认位姿时空一致则放行确认
  if (!local_manual_seed && !local_history_seed && second.converged &&
      score_of(second) > score_of(best) - p_.reloc_ambiguity_margin) {
    bool agrees_with_pending = false;
    if (auto_reloc_streak_ > 0) {
      const Pose cand_T_map_odom = normalized(best.T * kf.T_odom.inverse());
      const double pos_diff = (cand_T_map_odom.translation() - pending_auto_T_map_odom_.translation()).norm();
      const double rot_diff = rot_angle(pending_auto_T_map_odom_.inverse() * cand_T_map_odom);
      agrees_with_pending = (pos_diff <= 0.30 && rot_diff <= 6.0 * M_PI / 180.0);
    }
    if (!agrees_with_pending) {
      auto_reloc_streak_ = 0;
      log(fmt("[重定位] 关键帧 %d (全局) 检测到走廊/相似结构歧义，拒绝盲目通过：最优综合得分=%.2f vs 次优=%.2f "
              "(最优重合率=%.2f, 内点率=%.2f)",
              kf.id, score_of(best), score_of(second), best.map_overlap_ratio, best.inlier_ratio));
      return false;
    }
  }

  // 自动全局重定位与失锁恢复：强制多关键帧时间一致性确认；SUSPECT 高重合原位恢复允许 1 帧秒回
  const int required_confirm =
      (local_manual_seed || fast_suspect_recover) ? 1 : std::max(1, p_.reloc_confirm_keyframes);
  if (required_confirm > 1) {
    const Pose cand_T_map_odom = normalized(best.T * kf.T_odom.inverse());
    if (auto_reloc_streak_ > 0) {
      const double pos_diff = (cand_T_map_odom.translation() - pending_auto_T_map_odom_.translation()).norm();
      const double rot_diff = rot_angle(pending_auto_T_map_odom_.inverse() * cand_T_map_odom);
      if (pos_diff <= 0.30 && rot_diff <= 6.0 * M_PI / 180.0) {
        ++auto_reloc_streak_;
      } else {
        log(fmt("[重定位] 关键帧 %d (%s) 候选与上一帧不一致 (位移差=%.2fm, 角度差=%.1f°)，重新累计确认 (1/%d)",
                kf.id, local_history_seed ? "历史局部" : "全局", pos_diff, rot_diff * 180.0 / M_PI,
                required_confirm));
        pending_auto_T_map_odom_ = cand_T_map_odom;
        auto_reloc_streak_ = 1;
      }
    } else {
      pending_auto_T_map_odom_ = cand_T_map_odom;
      auto_reloc_streak_ = 1;
    }

    if (auto_reloc_streak_ < required_confirm) {
      log(fmt("[重定位] 关键帧 %d (%s) 初次匹配达标 (%d/%d)，等待下一关键帧二次验证："
              "候选位置=(%.2f, %.2f, %.2f) 航向=%.1f°, 地图重合率=%.2f, 总内点率=%.2f, 立面内点率=%.2f, RMSE=%.3fm",
              kf.id, local_history_seed ? "历史局部" : "全局", auto_reloc_streak_, required_confirm,
              best.T.translation().x(), best.T.translation().y(), best.T.translation().z(),
              yaw_of(best.T.linear()) * 180.0 / M_PI, best.map_overlap_ratio, best.inlier_ratio,
              best.wall_inlier_ratio, best.rmse));
      return false;
    }
  }

  anchor_at(kf, best.T, best.sqrt_info);
  ++stats_.relocalizations;
  const char* mode_desc =
      local_manual_seed ? "人工/Home精配准" : (local_history_seed ? "历史邻域局部恢复" : "高门槛全图全局确认");
  log(fmt("[重定位] 三维重定位通过！模式=%s, 关键帧=%d, 位置=(%.2f, %.2f, %.2f), 航向=%.1f°, "
          "地图重合率=%.2f, 总内点率=%.2f, 立面内点率=%.2f(%d点), RMSE=%.3fm",
          mode_desc, kf.id, best.T.translation().x(), best.T.translation().y(), best.T.translation().z(),
          yaw_of(best.T.linear()) * 180.0 / M_PI, best.map_overlap_ratio, best.inlier_ratio,
          best.wall_inlier_ratio, best.wall_inliers, best.rmse));
  return true;
}

void Backend::handle_localization(Keyframe& kf, bool new_session) {
  if (!prior_map_) {
    if (state_ == State::kInitializing && kf.id == 0) log("[重定位] 错误：当前处于定位模式，但未加载三维先验地图！");
    return;
  }
  if (state_ == State::kInitializing || state_ == State::kLost) {
    const bool use_pred = state_ == State::kLost ? ever_trusted_ : p_.has_initial_pose;
    if (state_ == State::kInitializing && p_.has_initial_pose && manual_pose_pending_ && !has_manual_body_pose_) {
      T_map_odom_ = p_.initial_pose;
    }
    if (relocalize(kf, use_pred)) set_state(State::kNormal, "三维重定位校验通过");
    return;
  }

  // No gravity factor here: the prior map observes roll and pitch, and the front end's gravity can be
  // off for a while after a start in motion.
  graph_.add_node(kf.id, kf.T_map);
  if (!new_session && graph_.has_node(kf.id - 1)) add_odometry_factor(*kfs_[kf.id - 1], kf);
  else graph_.add_prior(kf.id, kf.T_map, sqrt_info_from_sigmas(Vec6::Constant(1.0)));

  if (state_ == State::kSuspect) {
    if (relocalize(kf, true)) {
      set_state(State::kNormal, "可疑状态重定位恢复成功");
    } else if (++reloc_failures_ >= p_.suspect_to_lost) {
      set_state(State::kLost, "连续重定位失败，判定定位丢失并重置前端里程计");
      graph_.clear();
      waiting_reset_ = true;
      ++stats_.frontend_resets;
      if (reset_cb_) reset_cb_();
    }
    return;
  }

  // NORMAL / OBS_DEGRADED: scan-to-map factor around the prediction.
  ++stats_.map_tried;
  const RegistrationResult r = register_scan(*prior_map_, registration_source(kf), kf.T_map, p_.reg, false);
  bool conflict = false;
  bool accepted_good_obs = false;
  const bool pose_jump_bad =
      r.converged &&
      ((r.T.translation() - kf.T_map.translation()).norm() > 1.5 ||
       (r.T.linear() * kf.up_body).z() < 0.927183855);  // cos(22 deg)
  if (!r.converged || r.rank < 3 || r.inlier_ratio < p_.min_inlier_ratio || r.rmse > p_.max_rmse ||
      r.map_overlap_ratio < 0.45 || pose_jump_bad) {
    ++stats_.map_rejected_quality;
    if (r.num_points > 200) {
      conflict = true;
      log(fmt("[定位跟踪] 关键帧 %d 地图匹配异常：conv=%d rank=%d 重合率=%.2f 内点率=%.2f RMSE=%.3fm jump=%d",
              kf.id, r.converged ? 1 : 0, r.rank, r.map_overlap_ratio, r.inlier_ratio, r.rmse,
              pose_jump_bad ? 1 : 0));
    }
  } else {
    const Innovation inn = graph_.innovation_prior(kf.id, r.T, r.sqrt_info);
    if (inn.valid && inn.nis <= chi2_quantile(inn.dof, p_.nis_prob)) {
      graph_.add_prior(kf.id, r.T, r.sqrt_info, p_.huber);
      ++stats_.map_accepted;
      conflicts_ = 0;
      if (r.rank >= 6) {
        anchored_z_ = has_anchored_z_ ? (0.8 * anchored_z_ + 0.2 * r.T.translation().z()) : r.T.translation().z();
        has_anchored_z_ = true;
      }
      set_state(State::kNormal, "点云与地图匹配正常");
      // 仅在定位高度可信（6自由度满秩 + 高内点率 + 高地图重合率 + 低RMSE + 车身水平<=15°）时才允许用过滤后点云更新先验地图
      const double up_z = (r.T.linear() * kf.up_body).z();
      constexpr double kMaxUpdateTiltCos = 0.965925826;  // cos(15 deg)
      accepted_good_obs = (r.rank >= 6 && r.inlier_ratio >= p_.map_update_min_inlier_ratio &&
                           r.map_overlap_ratio >= 0.72 && r.rmse <= p_.map_update_max_rmse &&
                           up_z >= kMaxUpdateTiltCos);
    } else {
      ++stats_.map_rejected_nis;
      conflict = true;
      log(fmt("[定位跟踪] 关键帧 %d 地图观测因子被拒绝：NIS=%.1f/%d, 总内点率=%.2f, 地图重合率=%.2f",
              kf.id, inn.nis, inn.dof, r.inlier_ratio, r.map_overlap_ratio));
    }
  }
  if (conflict) {
    ++conflicts_;
    if (conflicts_ >= p_.degraded_to_suspect) {
      set_state(State::kSuspect, fmt("连续 %d 帧观测与地图冲突，进入可疑核验状态", conflicts_));
      reloc_failures_ = 0;
    } else {
      set_state(State::kObsDegraded, "当前点云观测与地图预测存在局部冲突");
    }
  }
  optimize_and_update();
  if (p_.local_map_update_enabled && ever_trusted_ && state_ == State::kNormal && conflicts_ == 0 &&
      accepted_good_obs && map_updater_) {
    update_local_map(kf);
  }
  while (static_cast<int>(graph_.size()) > p_.window) {
    const int oldest = graph_.ids().front();
    graph_.marginalize_oldest();
    kfs_[oldest]->cloud.clear();
    kfs_[oldest]->cloud.shrink_to_fit();
  }
}

void Backend::update_local_map(Keyframe& kf) {
  const auto& body_pts = kf.dense_cloud.empty() ? kf.cloud : kf.dense_cloud;
  if (!map_updater_ || body_pts.empty()) return;
  auto& up = *map_updater_;
  const Eigen::Vector3d origin = kf.T_map.translation();
  const double rx = origin.x(), ry = origin.y(), rz = origin.z();
  const double max_r = p_.local_update_radius;
  const double z_low = rz + p_.pgm_slice_z_min;
  const double z_high = rz + p_.pgm_slice_z_max;

  // 仅使用 zhao_lio 去畸变/滤波并与地图紧耦合优化后的三维点云
  const std::vector<Eigen::Vector3f> w_pts = transform(body_pts, kf.T_map);

  struct HitAcc {
    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    int count = 0;
  };
  std::unordered_map<uint64_t, HitAcc> hits_3d;
  std::unordered_set<uint64_t> halo_cols_10cm;
  std::unordered_set<uint64_t> free_cols_10cm;

  std::unordered_set<std::size_t> hit_cells_pgm;
  std::unordered_set<std::size_t> halo_cells_pgm;
  std::unordered_set<std::size_t> free_cells_pgm;

  constexpr float inv10 = 1.0f / LocalMapUpdater::kLeaf3d;

  // 第 1 遍：统计近距离新增障碍体素 + 建立立面碰撞保护光环（杜绝擦除真实墙面/桌角）
  for (const auto& p : w_pts) {
    const double dx = p.x() - rx;
    const double dy = p.y() - ry;
    const double dz_rel = p.z() - rz;
    const double dist_2d = std::hypot(dx, dy);
    const double dist_3d = std::sqrt(dx * dx + dy * dy + dz_rel * dz_rel);
    if (dist_3d < 0.32) continue;

    if (dist_2d <= max_r) {
      auto& h = hits_3d[LocalMapUpdater::key3d_pt(p)];
      h.sum += p;
      ++h.count;
    }

    if (p.z() >= z_low && p.z() <= z_high) {
      const int32_t cx10 = static_cast<int32_t>(std::floor(p.x() * inv10));
      const int32_t cy10 = static_cast<int32_t>(std::floor(p.y() * inv10));
      for (int32_t ox = -1; ox <= 1; ++ox) {
        for (int32_t oy = -1; oy <= 1; ++oy) {
          halo_cols_10cm.insert(LocalMapUpdater::key2d(cx10 + ox, cy10 + oy));
        }
      }
      if (up.has_pgm) {
        const int col = static_cast<int>(std::floor((p.x() - up.pgm_ox) / up.pgm_res));
        const int row = static_cast<int>(std::floor((p.y() - up.pgm_oy) / up.pgm_res));
        if (col >= 0 && col < up.pgm_w && row >= 0 && row < up.pgm_h) {
          if (dist_2d <= max_r) {
            hit_cells_pgm.insert(static_cast<std::size_t>(row) * up.pgm_w + col);
          }
          for (int dr = -1; dr <= 1; ++dr) {
            for (int dc = -1; dc <= 1; ++dc) {
              const int nr = row + dr, nc = col + dc;
              if (nr >= 0 && nr < up.pgm_h && nc >= 0 && nc < up.pgm_w) {
                halo_cells_pgm.insert(static_cast<std::size_t>(nr) * up.pgm_w + nc);
              }
            }
          }
        }
      }
    }
  }

  // 第 2 遍：沿障碍高度带的自由射线追踪穿透空间（用于清除已搬走的旧障碍）
  for (const auto& p : w_pts) {
    if (p.z() < z_low || p.z() > z_high) continue;
    const double dx = p.x() - rx;
    const double dy = p.y() - ry;
    const double len = std::hypot(dx, dy);
    if (len < 0.55) continue;
    const double clear_end = std::min(len - 0.20, max_r);
    if (clear_end <= 0.32) continue;
    const double ux = dx / len;
    const double uy = dy / len;
    for (double d = 0.32; d <= clear_end; d += 0.04) {
      const double sx = rx + ux * d;
      const double sy = ry + uy * d;
      const int32_t cx10 = static_cast<int32_t>(std::floor(sx * inv10));
      const int32_t cy10 = static_cast<int32_t>(std::floor(sy * inv10));
      const uint64_t k10 = LocalMapUpdater::key2d(cx10, cy10);
      if (halo_cols_10cm.find(k10) == halo_cols_10cm.end()) {
        free_cols_10cm.insert(k10);
      }
      if (up.has_pgm) {
        const int col = static_cast<int>(std::floor((sx - up.pgm_ox) / up.pgm_res));
        const int row = static_cast<int>(std::floor((sy - up.pgm_oy) / up.pgm_res));
        if (col >= 0 && col < up.pgm_w && row >= 0 && row < up.pgm_h) {
          const std::size_t kpgm = static_cast<std::size_t>(row) * up.pgm_w + col;
          if (halo_cells_pgm.find(kpgm) == halo_cells_pgm.end()) {
            free_cells_pgm.insert(kpgm);
          }
        }
      }
    }
  }

  // 更新 3D 体素置信度（单关键帧内至少命中 >=2 个滤波后点滤除玻璃离群飞点，且连续 >=2 帧一致命中才写入 map.pcd / prior_map_）
  std::vector<Eigen::Vector3f> newly_confirmed_3d;
  for (const auto& kv : hits_3d) {
    if (kv.second.count < 2) continue;
    const Eigen::Vector3f mean_pt = kv.second.sum / static_cast<float>(kv.second.count);
    auto it = up.voxels_3d.find(kv.first);
    if (it == up.voxels_3d.end()) {
      up.voxels_3d.emplace(kv.first, LocalMapUpdater::VoxEntry{mean_pt, 2, false});
    } else {
      auto& vox = it->second;
      vox.pt = 0.8f * vox.pt + 0.2f * mean_pt;
      vox.score = (vox.score <= 0) ? 2 : static_cast<int8_t>(std::min(10, vox.score + 2));
      if (vox.score >= 3 && !vox.in_prior) {
        vox.in_prior = true;
        newly_confirmed_3d.push_back(vox.pt);
        up.dirty_3d = true;
      }
    }
  }

  if (!free_cols_10cm.empty()) {
    const int64_t min_ix = static_cast<int64_t>(std::floor((rx - max_r) * inv10));
    const int64_t max_ix = static_cast<int64_t>(std::floor((rx + max_r) * inv10));
    const int64_t min_iy = static_cast<int64_t>(std::floor((ry - max_r) * inv10));
    const int64_t max_iy = static_cast<int64_t>(std::floor((ry + max_r) * inv10));
    const int64_t min_iz = static_cast<int64_t>(std::floor(z_low * inv10));
    const int64_t max_iz = static_cast<int64_t>(std::floor(z_high * inv10));

    for (const uint64_t col_key : free_cols_10cm) {
      const int32_t cx = static_cast<int32_t>(col_key >> 32);
      const int32_t cy = static_cast<int32_t>(col_key & 0xFFFFFFFFu);
      if (cx < min_ix || cx > max_ix || cy < min_iy || cy > max_iy) continue;
      for (int64_t cz = min_iz; cz <= max_iz; ++cz) {
        const uint64_t vk = LocalMapUpdater::key3d(cx, cy, cz);
        auto it = up.voxels_3d.find(vk);
        if (it == up.voxels_3d.end()) continue;
        const bool was_confirmed = it->second.score >= 3;
        it->second.score = static_cast<int8_t>(it->second.score - 2);
        if (was_confirmed && it->second.score < 3) {
          up.dirty_3d = true;
          ++up.cleared_3d_since_rebuild;
        }
        if (it->second.score <= 0) {
          up.voxels_3d.erase(it);
        }
      }
    }
  }

  if (!newly_confirmed_3d.empty() && prior_map_) {
    prior_map_->insert(newly_confirmed_3d);
  }
  if (up.cleared_3d_since_rebuild >= 250 && prior_map_) {
    const auto refreshed = up.export_confirmed_3d();
    if (refreshed.size() >= 200) {
      prior_map_->build(refreshed);
      up.cleared_3d_since_rebuild = 0;
    }
  }

  // 更新 2D map.pgm 栅格置信度
  if (up.has_pgm) {
    for (const std::size_t idx : hit_cells_pgm) {
      const bool was_occ = up.pgm_known[idx] && up.pgm_lo[idx] >= 3;
      up.pgm_known[idx] = 1;
      up.pgm_lo[idx] = (up.pgm_lo[idx] <= 0) ? 2 : static_cast<int8_t>(std::min(8, up.pgm_lo[idx] + 2));
      const bool now_occ = up.pgm_lo[idx] >= 3;
      if (was_occ != now_occ) up.dirty_pgm = true;
    }
    for (const std::size_t idx : free_cells_pgm) {
      const uint8_t prev_px = !up.pgm_known[idx] ? 205 : (up.pgm_lo[idx] >= 3 ? 0 : 254);
      up.pgm_known[idx] = 1;
      up.pgm_lo[idx] = static_cast<int8_t>(std::max(-4, up.pgm_lo[idx] - 2));
      const uint8_t next_px = up.pgm_lo[idx] >= 3 ? 0 : 254;
      if (prev_px != next_px) up.dirty_pgm = true;
    }
  }

  flush_local_map_updates(false);
}

// ---------------------------------------------------------------- map package and results

bool Backend::save_map(const std::string& dir, std::string* error) const {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(dir, ec);
  std::ofstream kf_file(fs::path(dir) / "keyframes.txt");
  std::ofstream cloud_file(fs::path(dir) / "clouds.bin", std::ios::binary);
  if (!kf_file || !cloud_file) { if (error) *error = "cannot write " + dir; return false; }
  kf_file << "# id time session x y z qx qy qz qw num_points (body cloud in clouds.bin, float32 xyz)\n"
          << std::fixed << std::setprecision(9);
  int saved = 0;
  for (const auto& kf : kfs_) {
    if (kf->cloud.empty()) continue;
    const Eigen::Quaterniond q(kf->T_map.linear());
    const Eigen::Vector3d t = kf->T_map.translation();
    kf_file << saved << ' ' << kf->time << ' ' << kf->session << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
            << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << ' ' << kf->cloud.size() << '\n';
    const uint32_t n = static_cast<uint32_t>(kf->cloud.size());
    cloud_file.write(reinterpret_cast<const char*>(&n), sizeof(n));
    for (const auto& p : kf->cloud) cloud_file.write(reinterpret_cast<const char*>(p.data()), 3 * sizeof(float));
    ++saved;
  }
  if (!zhao_lio::write_pcd((fs::path(dir) / "map.pcd").string(), map_cloud(0.1f))) {
    if (error) *error = "cannot write map.pcd";
    return false;
  }
  return static_cast<bool>(kf_file) && static_cast<bool>(cloud_file);
}

bool Backend::load_map(const std::string& path, std::string* error) {
  namespace fs = std::filesystem;
  std::vector<Eigen::Vector3f> pts;
  map_kf_poses_.clear();
  map_kf_up_.clear();
  sc_db_.clear();
  map_updater_.reset();
  if (fs::is_directory(path)) {
    std::ifstream kf_file(fs::path(path) / "keyframes.txt");
    std::ifstream cloud_file(fs::path(path) / "clouds.bin", std::ios::binary);
    if (!kf_file || !cloud_file) { if (error) *error = path + ": missing keyframes.txt or clouds.bin"; return false; }
    std::string line;
    while (std::getline(kf_file, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::istringstream ss(line);
      int id, session;
      double time, x, y, z, qx, qy, qz, qw;
      std::size_t n;
      if (!(ss >> id >> time >> session >> x >> y >> z >> qx >> qy >> qz >> qw >> n)) continue;
      uint32_t stored = 0;
      cloud_file.read(reinterpret_cast<char*>(&stored), sizeof(stored));
      std::vector<Eigen::Vector3f> cloud(stored);
      cloud_file.read(reinterpret_cast<char*>(cloud.data()), static_cast<std::streamsize>(stored * 3 * sizeof(float)));
      if (!cloud_file || stored != n) { if (error) *error = path + ": clouds.bin does not match keyframes.txt"; return false; }
      const Pose T = pose_from(Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix(), {x, y, z});
      // The map frame is gravity aligned (mapping keeps keyframes on the front end's gravity).
      const Eigen::Vector3d up = T.linear().transpose() * Eigen::Vector3d::UnitZ();
      map_kf_poses_.push_back(T);
      map_kf_up_.push_back(up);
      Pose level = Pose::Identity();
      level.linear() = leveling(up);
      sc_db_.add(ScanContext::make(transform(cloud, level), p_.sc));
      const std::vector<Eigen::Vector3f> w = transform(cloud, T);
      pts.insert(pts.end(), w.begin(), w.end());
    }
    // 优先使用已包含历史局部更新的 map.pcd 构建三维匹配地图，下次启动直接感知新环境布局
    const fs::path pcd_file = fs::path(path) / "map.pcd";
    if (fs::is_regular_file(pcd_file)) {
      std::vector<Eigen::Vector3f> pcd_pts;
      if (read_pcd(pcd_file.string(), pcd_pts, nullptr) && !pcd_pts.empty()) {
        pts = std::move(pcd_pts);
      }
    }
    if (p_.mode == Mode::kLocalization && p_.local_map_update_enabled && !pts.empty()) {
      map_updater_ = std::make_unique<LocalMapUpdater>();
      map_updater_->map_dir = fs::path(path);
      map_updater_->init_3d(pts);
      map_updater_->try_load_pgm(fs::path(path));
    }
  } else if (!read_pcd(path, pts, error)) {
    return false;
  }
  if (pts.empty()) { if (error) *error = path + ": empty map"; return false; }
  prior_map_ = std::make_unique<TargetMap>(p_.reg);
  prior_map_->build(pts);
  log(fmt("[重定位] 已加载三维先验地图：共 %zu 个三维点，%zu 个重定位关键帧描述子", pts.size(), sc_db_.size()));
  return true;
}

std::vector<Backend::TimedPose> Backend::optimized_trajectory() const {
  std::vector<TimedPose> out;
  out.reserve(frames_.size());
  for (const Frame& f : frames_) out.push_back({f.time, kfs_[f.kf]->T_map * f.T_kf_body});
  return out;
}

std::vector<Backend::TimedPose> Backend::keyframe_poses() const {
  std::vector<TimedPose> out;
  for (const auto& kf : kfs_) out.push_back({kf->time, kf->T_map});
  return out;
}

std::vector<Eigen::Vector3f> Backend::map_cloud(float voxel) const {
  std::vector<Eigen::Vector3f> all;
  for (const auto& kf : kfs_) {
    const std::vector<Eigen::Vector3f> w = transform(kf->cloud, kf->T_map);
    all.insert(all.end(), w.begin(), w.end());
  }
  return voxel > 0 ? voxel_filter(all, voxel) : all;
}

}  // namespace zhao_lio_backend
