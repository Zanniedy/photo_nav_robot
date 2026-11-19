// 离线回放：record_vio_data.py 录的数据（frames/*.jpg + frames.csv + bag_to_csv.py 转的 CSV）→ 和 fusion_odom_node 同一套前端 / 后端
//   vio_replay <数据目录> [fusion_odom.yaml] [key=value ...]
//   参数先读 fusion_odom.yaml 的 fusion_odom.ros__parameters，命令行 key=value 覆盖（名字和 fusion_odom_node 参数一样）
//   输出：<数据目录>/vio_replay.csv（每帧：t,x,y,z,yaw,speed,kf,landmarks,new_lm,vis_factors,tri_reproj,tri_err_med）
//         每秒一行统计；结束时和 lio_ekf_odom 比（起点对齐后的终点差、路程、yaw 变化）
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include "estimator.hpp"
#include "feature_tracks.hpp"
#include "frontend.hpp"

namespace {

std::string expand(const std::string& p) {
    if (!p.empty() && p[0] == '~') {
        const char* h = std::getenv("HOME");
        return std::string(h ? h : "") + p.substr(1);
    }
    return p;
}

std::vector<std::vector<double>> load_csv(const std::string& path) {
    std::vector<std::vector<double>> rows;
    std::ifstream f(path);
    std::string line;
    std::getline(f, line);   // 表头
    while (std::getline(f, line)) {
        std::vector<double> r;
        std::stringstream ss(line);
        std::string c;
        while (std::getline(ss, c, ',')) r.push_back(std::stod(c));
        if (!r.empty()) rows.push_back(r);
    }
    return rows;
}

// 参数：yaml 的 ros__parameters + 命令行覆盖，都转成字符串存
struct Params {
    std::map<std::string, YAML::Node> m;
    template <class T>
    T get(const std::string& k, const T& def) const {
        const auto it = m.find(k);
        if (it == m.end()) return def;
        try { return it->second.as<T>(); } catch (...) { return def; }
    }
};

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "用法: vio_replay <数据目录> [fusion_odom.yaml] [key=value ...]\n");
        return 1;
    }
    const std::string dir = expand(argv[1]);
    Params P;
    int argi = 2;
    if (argc > 2 && std::string(argv[2]).find('=') == std::string::npos) {
        const YAML::Node y = YAML::LoadFile(expand(argv[2]));
        for (const auto& kv : y["fusion_odom"]["ros__parameters"]) P.m[kv.first.as<std::string>()] = kv.second;
        argi = 3;
    }
    for (int i = argi; i < argc; ++i) {
        const std::string s = argv[i];
        const auto eq = s.find('=');
        if (eq == std::string::npos) continue;
        P.m[s.substr(0, eq)] = YAML::Load(s.substr(eq + 1));
        std::printf("覆盖 %s\n", s.c_str());
    }

    // 内参
    const YAML::Node ci = YAML::LoadFile(expand(P.get<std::string>("camera_info", "~/max_robot/calib/vio_camera_info.yaml")));
    cv::Mat K(3, 3, CV_64F), D;
    {
        const auto k = ci["camera_matrix"]["data"].as<std::vector<double>>();
        for (int i = 0; i < 9; ++i) K.at<double>(i / 3, i % 3) = k[i];
        D = cv::Mat(ci["distortion_coefficients"]["data"].as<std::vector<double>>(), true).reshape(1, 1);
    }
    vio::FrontendParams fp;
    fp.grid = P.get("grid", fp.grid);
    fp.per_cell = P.get("per_cell", fp.per_cell);
    fp.min_dist = P.get("min_dist", fp.min_dist);
    fp.min_ratio = P.get("min_ratio", fp.min_ratio);
    fp.win = P.get("klt_win", fp.win);
    fp.levels = P.get("klt_levels", fp.levels);
    fp.fb_max = P.get("fb_max", fp.fb_max);
    fp.ransac_px = P.get("ransac_px", fp.ransac_px);
    fp.replenish = P.get("replenish", fp.replenish);
    vio::EstimatorParams ep;
    const auto xyz = P.get<std::vector<double>>("cam_xyz", {0, 0, 0});
    const auto rpy = P.get<std::vector<double>>("cam_rpy_deg", {0, 0, 90});
    const double d2r = M_PI / 180;
    ep.T_imu_cam = gtsam::Pose3(gtsam::Rot3::RzRyRx(rpy[0] * d2r, rpy[1] * d2r, rpy[2] * d2r),
                                gtsam::Point3(xyz[0], xyz[1], xyz[2]));
    ep.fx = K.at<double>(0, 0);
#define EP(name) ep.name = P.get(#name, ep.name)
    EP(gyro_noise); EP(acc_noise); EP(gyro_bias_rw); EP(acc_bias_rw); EP(init_time); EP(pix_sigma); EP(lag);
    EP(imu_max_linear_acc); EP(imu_max_gyro_norm);
    EP(use_vision); EP(use_lio); EP(lio_sigma_xy); EP(lio_sigma_xy_per_m); EP(lio_sigma_yaw); EP(lio_sigma_yaw_per_rad);
    EP(min_parallax_deg); EP(max_new_landmarks); EP(min_obs); EP(max_tri_err_px); EP(kf_min_dt); EP(kf_max_dt);
    EP(kf_parallax); EP(planar); EP(planar_z); EP(planar_rp); EP(zupt); EP(max_speed); EP(huber_k);
#undef EP
    ep.loop.enable = P.get("loop_enable", ep.loop.enable);
    const double cam_latency = P.get("cam_latency", 0.03);
    const int frame_skip = std::max(1, P.get("frame_skip", 1));   // 每 N 帧处理一帧（节点里跳过的帧只 grab 不解码）
    const double lio_delay = P.get("lio_delay", 0.15);   // lio 消息比扫描时间戳晚多久到（实测 odom 延迟 ~0.12s）
    const std::string features_dir = expand(P.get<std::string>("features_dir", ""));
    const std::string output_csv = expand(P.get<std::string>("output_csv", dir + "/vio_replay.csv"));
    const int opencv_threads = P.get("opencv_threads", 0);
    if (opencv_threads > 0) cv::setNumThreads(opencv_threads);
    cv::setRNGSeed(P.get("seed", 7));
    std::printf("cam_latency %.3f  cam_rpy (%.1f, %.1f, %.1f)  use_lio %d  use_vision %d  acc_noise %.3f\n", cam_latency,
                rpy[0], rpy[1], rpy[2], ep.use_lio, ep.use_vision, ep.acc_noise);

    const auto frames = load_csv(dir + "/frames.csv");
    const auto imu = load_csv(dir + "/robot_imu.csv");
    const auto lio = load_csv(dir + "/lio_odom.csv");
    const auto still = load_csv(dir + "/imu_odom_still.csv");
    const auto ekf = load_csv(dir + "/lio_ekf_odom.csv");
    std::printf("帧 %zu，IMU %zu，lio %zu\n", frames.size(), imu.size(), lio.size());

    vio::Frontend fe(fp, K, D);
    vio::Estimator est(ep);
    auto orb = cv::ORB::create(500, 1.2f, 4, 15, 0, 2, cv::ORB::HARRIS_SCORE, 31, 20);
    std::size_t ii = 0, li = 0, si = 0;
    std::ofstream out(output_csv);
    std::ofstream frontend_out(output_csv + ".frontend.csv");
    if (!out || !frontend_out) {
        std::fprintf(stderr, "cannot open output: %s\n", output_csv.c_str());
        return 2;
    }
    out << "t,x,y,z,yaw,speed,kf,landmarks,new_lm,vis_factors,tri_reproj,tri_err_med,resets,frame\n";
    frontend_out << "frame,t,points,tracked,median_age,frontend_ms,backend_ms,keyframe,running,resets\n";
    double last_print = -1e9, fe_ms = 0, be_ms = 0;
    int nproc = 0;
    gtsam::NavState first, nav;
    bool have_first = false;
    double t_first = 0;
    long fcount = 0;
    for (const auto& fr : frames) {
        if (fcount++ % frame_skip) continue;
        const double t_recv = fr[1];
        const double t = t_recv - cam_latency;
        // 收到这一帧时已经到了的数据：IMU（到 t_recv）、lio（扫描时间 + lio_delay ≤ t_recv）、静止标志
        while (ii < imu.size() && imu[ii][0] <= t_recv) {
            const auto& m = imu[ii++];
            est.add_imu(m[0], {m[1], m[2], m[3]}, {m[4], m[5], m[6]});
        }
        while (li < lio.size() && lio[li][0] + lio_delay <= t_recv) {
            const auto& m = lio[li++];
            est.add_lio(m[0], m[1], m[2], m[3], m[4] < 1.0);
        }
        while (si < still.size() && still[si][0] <= t_recv) est.set_still(still[si++][1] > 0.5);
        char name[32];
        std::snprintf(name, sizeof(name), "/frames/%06d.jpg", static_cast<int>(fr[0]));
        const cv::Mat gray = cv::imread(dir + name, cv::IMREAD_GRAYSCALE);
        if (gray.empty()) continue;
        const auto t0 = std::chrono::steady_clock::now();
        std::vector<vio::Feature> feats;
        try {
            if (features_dir.empty()) {
                feats = fe.track(gray);
            } else {
                char feature_name[32];
                std::snprintf(feature_name, sizeof(feature_name), "/%06d.csv", static_cast<int>(fr[0]));
                feats = vio::load_feature_tracks(features_dir + feature_name, K, D, gray.size());
            }
        } catch (const std::exception& error) {
            std::fprintf(stderr, "frame %d: %s\n", static_cast<int>(fr[0]), error.what());
            return 2;
        }
        const auto t1 = std::chrono::steady_clock::now();
        const bool keyframe = est.add_frame(t, feats);
        if (keyframe) {
            std::vector<cv::KeyPoint> kps;
            for (std::size_t i = 0; i < feats.size(); ++i) kps.emplace_back(feats[i].px, 31.f, -1.f, 0.f, 0, static_cast<int>(i));
            cv::Mat desc;
            orb->compute(gray, kps, desc);
            std::vector<int64_t> ids;
            for (const auto& kp : kps) ids.push_back(feats[kp.class_id].id);
            if (est.attach_descriptors(ids, desc)) std::printf("  回环 @%.1fs\n", t - frames[0][1]);
        }
        const auto t2 = std::chrono::steady_clock::now();
        const double frame_frontend_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        const double frame_backend_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
        fe_ms += frame_frontend_ms;
        be_ms += frame_backend_ms;
        std::vector<int> ages;
        int tracked = 0;
        for (const auto& feature : feats) {
            ages.push_back(feature.age);
            if (feature.age > 1) ++tracked;
        }
        std::sort(ages.begin(), ages.end());
        frontend_out << std::fixed << static_cast<int>(fr[0]) << ',' << t << ',' << feats.size() << ',' << tracked
                     << ',' << (ages.empty() ? 0 : ages[ages.size() / 2]) << ',' << frame_frontend_ms << ','
                     << frame_backend_ms << ',' << keyframe << ','
                     << (est.state() == vio::Estimator::State::kRunning) << ',' << est.stats().resets << '\n';
        ++nproc;
        if (!est.latest(t, nav)) continue;
        if (!have_first) { first = nav; have_first = true; t_first = t; }
        const auto& s = est.stats();
        const auto p = nav.pose().translation();
        out << std::fixed << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << nav.pose().rotation().yaw() << ','
            << nav.v().norm() << ',' << s.keyframes << ',' << s.landmarks << ',' << s.new_landmarks << ','
            << s.vision_factors << ',' << s.tri_reproj << ',' << s.tri_err_med << ',' << s.resets << ','
            << static_cast<int>(fr[0]) << '\n';
        if (t - last_print >= 1.0) {
            last_print = t;
            std::printf("[%5.1fs] pos (%+.2f, %+.2f, %+.2f) yaw %+6.1f v %.2f | 地标 %d 新 %d 视觉因子 %d | 三角化 就绪 %ld 视差小 %ld "
                        "重投影 %ld(中位 %.1fpx) 深度 %ld | lio 因子 %ld | 前端 %.1fms 后端 %.1fms\n",
                        t - frames[0][1], p.x(), p.y(), p.z(), nav.pose().rotation().yaw() / d2r, nav.v().norm(),
                        s.landmarks, s.new_landmarks, s.vision_factors, s.tri_ready, s.tri_parallax, s.tri_reproj,
                        s.tri_err_med, s.tri_depth, s.lio_factors, fe_ms / nproc, be_ms / nproc);
            fe_ms = be_ms = 0;
            nproc = 0;
        }
    }
    // 和 ekf 比：起点对齐（平移 + yaw），看终点
    if (have_first && !ekf.empty()) {
        auto ekf_at = [&](double t) {
            std::size_t i = 0;
            while (i + 1 < ekf.size() && ekf[i + 1][0] < t) ++i;
            return ekf[i];
        };
        const auto e0 = ekf_at(t_first), e1 = ekf.back();
        const double dyaw = e0[3] - first.pose().rotation().yaw();
        const double c = std::cos(dyaw), sn = std::sin(dyaw);
        const auto p0 = first.pose().translation(), p1 = nav.pose().translation();
        const double vx = c * (p1.x() - p0.x()) - sn * (p1.y() - p0.y()), vy = sn * (p1.x() - p0.x()) + c * (p1.y() - p0.y());
        const double ex = e1[1] - e0[1], ey = e1[2] - e0[2];
        double ey_aw = std::remainder(e1[3] - e0[3], 2 * M_PI), vy_aw = std::remainder(nav.pose().rotation().yaw() - first.pose().rotation().yaw(), 2 * M_PI);
        std::printf("\n终点（起点对齐到 ekf）：VIO (%+.3f, %+.3f) yaw %+.1f°  ekf (%+.3f, %+.3f) yaw %+.1f°  差 %.3fm\n", vx, vy,
                    vy_aw / d2r, ex, ey, ey_aw / d2r, std::hypot(vx - ex, vy - ey));
    }
    std::printf("重置 %ld 次，关键帧 %ld，IMU 拒绝 %ld 帧\n", est.stats().resets, est.stats().total_kf,
                est.stats().imu_rejected);
    return 0;
}
