#include "robot_planner_mpc/track_skeleton.hpp"

#include <sys/stat.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <queue>
#include <sstream>
#include <unordered_map>

namespace robot_planner_mpc {

namespace {

int64_t fileMtimeNs(const std::string& path) {
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) return 0;
  return static_cast<int64_t>(st.st_mtim.tv_sec) * 1000000000LL +
         static_cast<int64_t>(st.st_mtim.tv_nsec);
}

// 轻量零依赖 JSON 解析器（满足 tracks.json 任意字段顺序/缩进解析）
struct JsonVal {
  enum Type { kNull, kBool, kNumber, kString, kArray, kObject } type = kNull;
  bool b = false;
  double num = 0.0;
  std::string str;
  std::vector<JsonVal> arr;
  std::map<std::string, JsonVal> obj;

  const JsonVal* get(const std::string& key) const {
    if (type != kObject) return nullptr;
    auto it = obj.find(key);
    return (it == obj.end()) ? nullptr : &it->second;
  }
};

class JsonParser {
public:
  explicit JsonParser(const std::string& src) : s_(src) {}

  bool parse(JsonVal& out) {
    skipWs();
    if (!parseValue(out)) return false;
    skipWs();
    return pos_ == s_.size();
  }

private:
  void skipWs() {
    while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
      ++pos_;
    }
  }

  bool consume(char c) {
    skipWs();
    if (pos_ < s_.size() && s_[pos_] == c) {
      ++pos_;
      return true;
    }
    return false;
  }

  bool parseString(std::string& out) {
    skipWs();
    if (pos_ >= s_.size() || s_[pos_] != '"') return false;
    ++pos_;
    out.clear();
    while (pos_ < s_.size()) {
      const char c = s_[pos_++];
      if (c == '"') return true;
      if (c == '\\') {
        if (pos_ >= s_.size()) return false;
        const char e = s_[pos_++];
        switch (e) {
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          case 'u': {
            if (pos_ + 4 > s_.size()) return false;
            pos_ += 4;
            break;
          }
          default: out.push_back(e); break;
        }
      } else {
        out.push_back(c);
      }
    }
    return false;
  }

  bool parseNumber(double& out) {
    skipWs();
    const size_t start = pos_;
    if (pos_ < s_.size() && (s_[pos_] == '-' || s_[pos_] == '+')) ++pos_;
    bool has_digit = false;
    while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
      has_digit = true;
      ++pos_;
    }
    if (pos_ < s_.size() && s_[pos_] == '.') {
      ++pos_;
      while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        has_digit = true;
        ++pos_;
      }
    }
    if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < s_.size() && (s_[pos_] == '-' || s_[pos_] == '+')) ++pos_;
      while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    }
    if (!has_digit) return false;
    try {
      out = std::stod(s_.substr(start, pos_ - start));
      return std::isfinite(out);
    } catch (...) {
      return false;
    }
  }

  bool parseValue(JsonVal& out) {
    skipWs();
    if (pos_ >= s_.size()) return false;
    const char c = s_[pos_];
    if (c == '"') {
      out.type = JsonVal::kString;
      return parseString(out.str);
    }
    if (c == '{') {
      out.type = JsonVal::kObject;
      ++pos_;
      skipWs();
      if (consume('}')) return true;
      for (;;) {
        std::string key;
        if (!parseString(key)) return false;
        if (!consume(':')) return false;
        JsonVal val;
        if (!parseValue(val)) return false;
        out.obj[std::move(key)] = std::move(val);
        if (consume('}')) return true;
        if (!consume(',')) return false;
      }
    }
    if (c == '[') {
      out.type = JsonVal::kArray;
      ++pos_;
      skipWs();
      if (consume(']')) return true;
      for (;;) {
        JsonVal val;
        if (!parseValue(val)) return false;
        out.arr.push_back(std::move(val));
        if (consume(']')) return true;
        if (!consume(',')) return false;
      }
    }
    if (s_.compare(pos_, 4, "true") == 0) {
      out.type = JsonVal::kBool;
      out.b = true;
      pos_ += 4;
      return true;
    }
    if (s_.compare(pos_, 5, "false") == 0) {
      out.type = JsonVal::kBool;
      out.b = false;
      pos_ += 5;
      return true;
    }
    if (s_.compare(pos_, 4, "null") == 0) {
      out.type = JsonVal::kNull;
      pos_ += 4;
      return true;
    }
    out.type = JsonVal::kNumber;
    return parseNumber(out.num);
  }

  const std::string& s_;
  size_t pos_ = 0;
};

}  // namespace

void TrackSkeleton::clear() {
  nodes_.clear();
  edges_.clear();
}

void TrackSkeleton::setCorridorHalfWidth(double half_width) {
  if (std::isfinite(half_width)) {
    corridor_half_width_ = std::clamp(half_width, 0.20, 3.00);
  }
}

void TrackSkeleton::setGraph(std::vector<TrackNode> nodes,
                             std::vector<TrackEdge> edges,
                             bool enabled,
                             double corridor_half_width) {
  nodes_ = std::move(nodes);
  edges_.clear();
  const int n = static_cast<int>(nodes_.size());
  for (const auto& e : edges) {
    if (e.u >= 0 && e.u < n && e.v >= 0 && e.v < n && e.u != e.v) {
      edges_.push_back(e);
    }
  }
  enabled_ = enabled;
  setCorridorHalfWidth(corridor_half_width);
}

bool TrackSkeleton::loadFromJsonFile(const std::string& json_path, std::string* err) {
  json_path_ = json_path;
  std::ifstream ifs(json_path);
  if (!ifs.is_open()) {
    if (err) *err = "cannot open tracks file: " + json_path;
    return false;
  }
  std::ostringstream ss;
  ss << ifs.rdbuf();
  const std::string text = ss.str();

  JsonVal root;
  JsonParser parser(text);
  if (!parser.parse(root) || root.type != JsonVal::kObject) {
    if (err) *err = "invalid tracks json: " + json_path;
    return false;
  }

  bool en = true;
  if (const auto* v = root.get("enabled"); v && v->type == JsonVal::kBool) {
    en = v->b;
  }
  double half_w = corridor_half_width_;
  if (const auto* v = root.get("corridor_half_width"); v && v->type == JsonVal::kNumber) {
    half_w = v->num;
  }

  std::vector<TrackNode> new_nodes;
  std::unordered_map<std::string, int> id_to_idx;
  if (const auto* narr = root.get("nodes"); narr && narr->type == JsonVal::kArray) {
    new_nodes.reserve(narr->arr.size());
    for (size_t i = 0; i < narr->arr.size(); ++i) {
      const auto& item = narr->arr[i];
      if (item.type != JsonVal::kObject) continue;
      const auto* vx = item.get("x");
      const auto* vy = item.get("y");
      if (!vx || !vy || vx->type != JsonVal::kNumber || vy->type != JsonVal::kNumber) continue;
      TrackNode nd;
      if (const auto* vid = item.get("id"); vid && vid->type == JsonVal::kString && !vid->str.empty()) {
        nd.id = vid->str;
      } else {
        nd.id = "n" + std::to_string(i);
      }
      nd.pos = Eigen::Vector2d(vx->num, vy->num);
      const int idx = static_cast<int>(new_nodes.size());
      id_to_idx[nd.id] = idx;
      new_nodes.push_back(std::move(nd));
    }
  }

  std::vector<TrackEdge> new_edges;
  if (const auto* earr = root.get("edges"); earr && earr->type == JsonVal::kArray) {
    new_edges.reserve(earr->arr.size());
    for (const auto& item : earr->arr) {
      if (item.type != JsonVal::kObject) continue;
      const auto* vu = item.get("u");
      const auto* vv = item.get("v");
      if (!vu || !vv) continue;
      int iu = -1;
      int iv = -1;
      if (vu->type == JsonVal::kString && vv->type == JsonVal::kString) {
        auto itu = id_to_idx.find(vu->str);
        auto itv = id_to_idx.find(vv->str);
        if (itu != id_to_idx.end() && itv != id_to_idx.end()) {
          iu = itu->second;
          iv = itv->second;
        }
      } else if (vu->type == JsonVal::kNumber && vv->type == JsonVal::kNumber) {
        iu = static_cast<int>(std::lround(vu->num));
        iv = static_cast<int>(std::lround(vv->num));
      }
      if (iu >= 0 && iu < static_cast<int>(new_nodes.size()) &&
          iv >= 0 && iv < static_cast<int>(new_nodes.size()) && iu != iv) {
        new_edges.push_back(TrackEdge{iu, iv});
      }
    }
  }

  setGraph(std::move(new_nodes), std::move(new_edges), en, half_w);
  last_mtime_ns_ = fileMtimeNs(json_path_);
  return true;
}

bool TrackSkeleton::reloadIfModified(std::string* err) {
  if (json_path_.empty()) return false;
  const int64_t mt = fileMtimeNs(json_path_);
  if (mt == 0 || mt == last_mtime_ns_) return false;
  return loadFromJsonFile(json_path_, err);
}

TrackSkeleton::Projection TrackSkeleton::projectOntoGraph(const Eigen::Vector2d& p) const {
  Projection best;
  best.dist = std::numeric_limits<double>::infinity();

  for (size_t i = 0; i < edges_.size(); ++i) {
    const Eigen::Vector2d& a = nodes_[static_cast<size_t>(edges_[i].u)].pos;
    const Eigen::Vector2d& b = nodes_[static_cast<size_t>(edges_[i].v)].pos;
    const Eigen::Vector2d ab = b - a;
    const double len2 = ab.squaredNorm();
    const double t = (len2 > 1e-12) ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    const Eigen::Vector2d proj = a + t * ab;
    const double d = (p - proj).norm();
    if (d < best.dist) {
      best.valid = true;
      best.edge_idx = static_cast<int>(i);
      best.node_idx = -1;
      best.t = t;
      best.pos = proj;
      best.dist = d;
    }
  }

  // 同时检查孤立节点或端点
  for (size_t i = 0; i < nodes_.size(); ++i) {
    const double d = (p - nodes_[i].pos).norm();
    if (d < best.dist - 1e-6) {
      best.valid = true;
      best.edge_idx = -1;
      best.node_idx = static_cast<int>(i);
      best.t = 0.0;
      best.pos = nodes_[i].pos;
      best.dist = d;
    }
  }

  return best;
}

void TrackSkeleton::appendResampled(std::vector<Eigen::Vector2d>& out,
                                    const Eigen::Vector2d& target,
                                    double spacing) {
  if (out.empty()) {
    out.push_back(target);
    return;
  }
  const Eigen::Vector2d prev = out.back();
  const Eigen::Vector2d diff = target - prev;
  const double dist = diff.norm();
  if (dist < 1e-4) return;
  const double step = std::max(0.05, spacing);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = 1; i <= n; ++i) {
    const double alpha = static_cast<double>(i) / static_cast<double>(n);
    out.push_back(prev + alpha * diff);
  }
}

bool TrackSkeleton::planGuidePolyline(const Eigen::Vector2d& start,
                                      const Eigen::Vector2d& goal,
                                      std::vector<Eigen::Vector2d>& out_polyline,
                                      double spacing) const {
  out_polyline.clear();
  if (nodes_.empty() || !start.allFinite() || !goal.allFinite()) return false;

  const Projection ps = projectOntoGraph(start);
  const Projection pg = projectOntoGraph(goal);
  if (!ps.valid || !pg.valid) return false;

  const int n_orig = static_cast<int>(nodes_.size());
  const int s_virt = n_orig;
  const int g_virt = n_orig + 1;
  const int n_total = n_orig + 2;

  std::vector<Eigen::Vector2d> coords(static_cast<size_t>(n_total));
  for (int i = 0; i < n_orig; ++i) coords[static_cast<size_t>(i)] = nodes_[static_cast<size_t>(i)].pos;
  coords[static_cast<size_t>(s_virt)] = ps.pos;
  coords[static_cast<size_t>(g_virt)] = pg.pos;

  std::vector<std::vector<std::pair<int, double>>> adj(static_cast<size_t>(n_total));
  auto addUndirected = [&](int a, int b) {
    if (a < 0 || b < 0 || a == b) return;
    const double w = (coords[static_cast<size_t>(a)] - coords[static_cast<size_t>(b)]).norm();
    adj[static_cast<size_t>(a)].emplace_back(b, w);
    adj[static_cast<size_t>(b)].emplace_back(a, w);
  };

  for (const auto& e : edges_) {
    addUndirected(e.u, e.v);
  }
  if (ps.edge_idx >= 0) {
    const auto& e = edges_[static_cast<size_t>(ps.edge_idx)];
    addUndirected(s_virt, e.u);
    addUndirected(s_virt, e.v);
  } else if (ps.node_idx >= 0) {
    addUndirected(s_virt, ps.node_idx);
  }

  if (pg.edge_idx >= 0) {
    const auto& e = edges_[static_cast<size_t>(pg.edge_idx)];
    addUndirected(g_virt, e.u);
    addUndirected(g_virt, e.v);
  } else if (pg.node_idx >= 0) {
    addUndirected(g_virt, pg.node_idx);
  }

  // 若起终点投影在同一条边（或极近）上，直连两个投影点避免绕回端点
  if (ps.edge_idx >= 0 && ps.edge_idx == pg.edge_idx) {
    addUndirected(s_virt, g_virt);
  }

  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> dist(static_cast<size_t>(n_total), kInf);
  std::vector<int> prev(static_cast<size_t>(n_total), -1);
  using P = std::pair<double, int>;
  std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
  dist[static_cast<size_t>(s_virt)] = 0.0;
  pq.emplace(0.0, s_virt);

  while (!pq.empty()) {
    const auto [d, u] = pq.top();
    pq.pop();
    if (d > dist[static_cast<size_t>(u)] + 1e-9) continue;
    if (u == g_virt) break;
    for (const auto& [v, w] : adj[static_cast<size_t>(u)]) {
      const double nd = d + w;
      if (nd < dist[static_cast<size_t>(v)]) {
        dist[static_cast<size_t>(v)] = nd;
        prev[static_cast<size_t>(v)] = u;
        pq.emplace(nd, v);
      }
    }
  }

  if (!std::isfinite(dist[static_cast<size_t>(g_virt)])) {
    return false;
  }

  std::vector<int> chain;
  for (int cur = g_virt; cur != -1; cur = prev[static_cast<size_t>(cur)]) {
    chain.push_back(cur);
  }
  std::reverse(chain.begin(), chain.end());

  out_polyline.push_back(start);
  for (int idx : chain) {
    appendResampled(out_polyline, coords[static_cast<size_t>(idx)], spacing);
  }
  appendResampled(out_polyline, goal, spacing);
  if (out_polyline.size() < 2) {
    out_polyline.push_back(goal);
  }
  return true;
}

double TrackSkeleton::distanceAndClosestPoint(const Eigen::Vector2d& p,
                                              const std::vector<Eigen::Vector2d>& polyline,
                                              Eigen::Vector2d* closest_out) {
  if (polyline.empty()) {
    if (closest_out) *closest_out = p;
    return std::numeric_limits<double>::infinity();
  }
  if (polyline.size() == 1) {
    if (closest_out) *closest_out = polyline[0];
    return (p - polyline[0]).norm();
  }

  double best_d2 = std::numeric_limits<double>::infinity();
  Eigen::Vector2d best_pt = polyline[0];
  for (size_t i = 0; i + 1 < polyline.size(); ++i) {
    const Eigen::Vector2d& a = polyline[i];
    const Eigen::Vector2d& b = polyline[i + 1];
    const Eigen::Vector2d ab = b - a;
    const double len2 = ab.squaredNorm();
    const double t = (len2 > 1e-12) ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    const Eigen::Vector2d proj = a + t * ab;
    const double d2 = (p - proj).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_pt = proj;
    }
  }
  if (closest_out) *closest_out = best_pt;
  return std::sqrt(best_d2);
}

}  // namespace robot_planner_mpc
