// 融合里程计 fusion_odom（包 robot_vio）：USB 朝天相机（节点自己开，V4L2 MJPG）+ /robot/imu + /lio_odom 紧耦合 → /fusion_odom
//   不发 TF、不进导航，先和 lio 对比（scripts/odom_align.py）
//   /fusion/state（String JSON 1Hz）：状态、特征点、关键帧、智能因子数、求解耗时、零偏
//   /fusion/tracks/compressed（5Hz，有订阅才画）：特征点 + 轨迹，网页 / rqt 看
//   服务 /fusion/reset：清空，下次静止时重新初始化
//   nav_output: true（launch_config.yaml 的 odom_source: vio）：给导航用——每帧把最新关键帧用 IMU 推到最新 IMU 时刻，
//     发平面 odom（nav_odom_topic，frame lio_odom → base_footprint，twist 在车体系）+ 同样的 TF，代替 lio_ekf_node。
//     VIO 重新初始化时位姿接着上次发的往下走（不跳），初始化完成前一直发最后的位姿
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <mutex>
#include <thread>

#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include <yaml-cpp/yaml.h>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "estimator.hpp"
#include "frontend.hpp"

namespace {

std::string expand(const std::string& p) {
    if (!p.empty() && p[0] == '~') {
        const char* h = std::getenv("HOME");
        return std::string(h ? h : "") + p.substr(1);
    }
    return p;
}

bool load_camera_info(const std::string& path, cv::Mat& K, cv::Mat& D, int& w, int& h) {
    try {
        const YAML::Node n = YAML::LoadFile(expand(path));
        const auto k = n["camera_matrix"]["data"].as<std::vector<double>>();
        const auto d = n["distortion_coefficients"]["data"].as<std::vector<double>>();
        K = cv::Mat(3, 3, CV_64F);
        for (int i = 0; i < 9; ++i) K.at<double>(i / 3, i % 3) = k[i];
        D = cv::Mat(d, true).reshape(1, 1);
        w = n["image_width"].as<int>();
        h = n["image_height"].as<int>();
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace

class FusionOdomNode : public rclcpp::Node {
public:
    FusionOdomNode() : Node("fusion_odom") {
        device_ = declare_parameter<std::string>("device", "/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0");
        width_ = declare_parameter<int>("width", 640);
        height_ = declare_parameter<int>("height", 480);
        fps_ = declare_parameter<int>("fps", 30);
        v4l2_ctrls_ = declare_parameter<std::string>(
            "v4l2_controls", "auto_exposure=3,exposure_dynamic_framerate=0");
        cam_latency_ = declare_parameter<double>("cam_latency", 0.03);   // s：曝光中点到 read() 返回，没标过
        const std::string calib = declare_parameter<std::string>("camera_info", "~/max_robot/calib/vio_camera_info.yaml");
        // 相机在 IMU 系（≈ base_link）的位姿。默认：朝正上方，画面上方 = 车头 → 光学系绕 z 转 +90°
        const auto xyz = declare_parameter<std::vector<double>>("cam_xyz", {0.0, 0.0, 0.0});
        const auto rpy = declare_parameter<std::vector<double>>("cam_rpy_deg", {0.0, 0.0, 90.0});
        frame_id_ = declare_parameter<std::string>("frame_id", "fusion_odom");
        child_id_ = declare_parameter<std::string>("child_frame_id", "imu_link");
        nav_output_ = declare_parameter<bool>("nav_output", false);
        nav_publish_tf_ = declare_parameter<bool>("nav_publish_tf", true);
        nav_topic_ = declare_parameter<std::string>("nav_odom_topic", "/fusion_nav_odom");
        nav_frame_ = declare_parameter<std::string>("nav_odom_frame", "lio_odom");
        nav_base_ = declare_parameter<std::string>("nav_base_frame", "base_footprint");

        vio::FrontendParams fp;
        fp.grid = declare_parameter<int>("grid", fp.grid);
        fp.per_cell = declare_parameter<int>("per_cell", fp.per_cell);
        fp.min_dist = declare_parameter<int>("min_dist", fp.min_dist);
        fp.min_ratio = declare_parameter<double>("min_ratio", fp.min_ratio);
        fp.win = declare_parameter<int>("klt_win", fp.win);
        fp.levels = declare_parameter<int>("klt_levels", fp.levels);
        fp.fb_max = declare_parameter<double>("fb_max", fp.fb_max);
        fp.ransac_px = declare_parameter<double>("ransac_px", fp.ransac_px);

        vio::EstimatorParams ep;
        const double d2r = M_PI / 180.0;
        ep.T_imu_cam = gtsam::Pose3(gtsam::Rot3::RzRyRx(rpy[0] * d2r, rpy[1] * d2r, rpy[2] * d2r),
                                    gtsam::Point3(xyz[0], xyz[1], xyz[2]));
        ep.gyro_noise = declare_parameter<double>("gyro_noise", ep.gyro_noise);
        ep.acc_noise = declare_parameter<double>("acc_noise", ep.acc_noise);
        ep.gyro_bias_rw = declare_parameter<double>("gyro_bias_rw", ep.gyro_bias_rw);
        ep.acc_bias_rw = declare_parameter<double>("acc_bias_rw", ep.acc_bias_rw);
        ep.imu_max_linear_acc = declare_parameter<double>("imu_max_linear_acc", ep.imu_max_linear_acc);
        ep.imu_max_gyro_norm = declare_parameter<double>("imu_max_gyro_norm", ep.imu_max_gyro_norm);
        ep.init_time = declare_parameter<double>("init_time", ep.init_time);
        ep.pix_sigma = declare_parameter<double>("pix_sigma", ep.pix_sigma);
        ep.lag = declare_parameter<double>("lag", ep.lag);
        ep.use_vision = declare_parameter<bool>("use_vision", ep.use_vision);
        ep.use_lio = declare_parameter<bool>("use_lio", ep.use_lio);
        ep.lio_sigma_xy = declare_parameter<double>("lio_sigma_xy", ep.lio_sigma_xy);
        ep.lio_sigma_xy_per_m = declare_parameter<double>("lio_sigma_xy_per_m", ep.lio_sigma_xy_per_m);
        ep.lio_sigma_yaw = declare_parameter<double>("lio_sigma_yaw", ep.lio_sigma_yaw);
        ep.lio_sigma_yaw_per_rad = declare_parameter<double>("lio_sigma_yaw_per_rad", ep.lio_sigma_yaw_per_rad);
        ep.min_parallax_deg = declare_parameter<double>("min_parallax_deg", ep.min_parallax_deg);
        ep.max_new_landmarks = declare_parameter<int>("max_new_landmarks", ep.max_new_landmarks);
        ep.min_obs = declare_parameter<int>("min_obs", ep.min_obs);
        ep.kf_min_dt = declare_parameter<double>("kf_min_dt", ep.kf_min_dt);
        ep.kf_max_dt = declare_parameter<double>("kf_max_dt", ep.kf_max_dt);
        ep.kf_parallax = declare_parameter<double>("kf_parallax", ep.kf_parallax);
        ep.planar = declare_parameter<bool>("planar", ep.planar);
        ep.planar_z = declare_parameter<double>("planar_z", ep.planar_z);
        ep.planar_rp = declare_parameter<double>("planar_rp", ep.planar_rp);
        ep.zupt = declare_parameter<bool>("zupt", ep.zupt);
        ep.max_speed = declare_parameter<double>("max_speed", ep.max_speed);
        ep.kf_still_dt = declare_parameter<double>("kf_still_dt", ep.kf_still_dt);
        fp.replenish = declare_parameter<double>("replenish", fp.replenish);
        auto& lp = ep.loop;
        lp.enable = declare_parameter<bool>("loop_enable", lp.enable);
        lp.radius = declare_parameter<double>("loop_radius", lp.radius);
        lp.min_gap = declare_parameter<double>("loop_min_gap", lp.min_gap);
        lp.db_time = declare_parameter<double>("loop_db_time", lp.db_time);
        lp.min_inliers = declare_parameter<int>("loop_min_inliers", lp.min_inliers);
        lp.max_xy = declare_parameter<double>("loop_max_xy", lp.max_xy);
        lp.max_yaw_deg = declare_parameter<double>("loop_max_yaw_deg", lp.max_yaw_deg);
        orb_ = cv::ORB::create(500, 1.2f, 4, 15, 0, 2, cv::ORB::HARRIS_SCORE, 31, 20);

        int cw = 0, ch = 0;
        if (!load_camera_info(calib, K_, D_, cw, ch)) {
            RCLCPP_FATAL(get_logger(), "读不了相机内参 %s（先标定）", calib.c_str());
            throw std::runtime_error("no camera_info");
        }
        if (cw != width_ || ch != height_)
            RCLCPP_WARN(get_logger(), "内参是 %dx%d 标的，现在用 %dx%d", cw, ch, width_, height_);
        ep.fx = K_.at<double>(0, 0);
        frontend_ = std::make_unique<vio::Frontend>(fp, K_, D_);
        est_ = std::make_unique<vio::Estimator>(ep);

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/fusion_odom", 10);
        if (nav_output_) {
            nav_pub_ = create_publisher<nav_msgs::msg::Odometry>(nav_topic_, 10);
            if (nav_publish_tf_) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            nav_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { nav_keepalive(); });
            RCLCPP_INFO(get_logger(), "导航输出：%s + TF %s→%s", nav_topic_.c_str(), nav_frame_.c_str(), nav_base_.c_str());
        }
        state_pub_ = create_publisher<std_msgs::msg::String>("/fusion/state", 10);
        img_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("/fusion/tracks/compressed", 1);
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/robot/imu", rclcpp::QoS(400).best_effort(), [this](sensor_msgs::msg::Imu::SharedPtr m) {
                // 只进队列：估计器在处理线程里优化时可能要几百 ms，不能在回调里等它的锁（会丢 IMU）
                std::lock_guard<std::mutex> lk(imu_mu_);
                imu_q_.push_back({rclcpp::Time(m->header.stamp).seconds(),
                                  {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z},
                                  {m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z}});
                imu_latest_ = imu_q_.back().t;
            });
        lio_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/lio_odom", rclcpp::QoS(10).best_effort(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
                const auto& q = m->pose.pose.orientation;
                const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
                std::lock_guard<std::mutex> lk(imu_mu_);
                lio_q_.push_back({rclcpp::Time(m->header.stamp).seconds(), m->pose.pose.position.x,
                                  m->pose.pose.position.y, yaw, m->pose.covariance[0] < 1.0});   // 被拒帧标 1e6
            });
        still_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/imu_odom/still", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::Bool::SharedPtr m) {
                still_ = m->data;
            });
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "/fusion/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                reset_requested_ = true;   // 处理线程里做，前端只在那个线程用
                res->success = true;
                res->message = "已清空，静止后重新初始化";
            });
        state_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_state(); });

        running_ = true;
        cam_thread_ = std::thread([this] { capture_loop(); });
        proc_thread_ = std::thread([this] { process_loop(); });
        RCLCPP_INFO(get_logger(), "融合里程计：%s %dx%d@%d，fx %.1f，相机 rpy (%.0f, %.0f, %.0f)°",
                    device_.c_str(), width_, height_, fps_, ep.fx, rpy[0], rpy[1], rpy[2]);
    }

    ~FusionOdomNode() override {
        running_ = false;
        frame_cv_.notify_all();
        if (cam_thread_.joinable()) cam_thread_.join();
        if (proc_thread_.joinable()) proc_thread_.join();
    }

private:
    struct Frame { double t; cv::Mat gray; cv::Mat bgr; };
    struct ImuMsg { double t; gtsam::Vector3 acc, gyro; };
    struct LioMsg { double t, x, y, yaw; bool valid; };
    struct Cache {
        vio::EstimatorStats es;
        bool running = false, ok = false;
        const char* why = "启动中";
        gtsam::NavState nav;
        gtsam::imuBias::ConstantBias bias;
        vio::LoopStats ls;
        std::size_t db = 0;
    };

    // 调用时持有 est_mu_
    void drain_imu() {
        std::deque<ImuMsg> q;
        std::deque<LioMsg> lq;
        {
            std::lock_guard<std::mutex> lk(imu_mu_);
            q.swap(imu_q_);
            lq.swap(lio_q_);
        }
        const long rejected_before = est_->stats().imu_rejected;
        for (const auto& m : q) est_->add_imu(m.t, m.acc, m.gyro);
        if (est_->stats().imu_rejected > rejected_before)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                "IMU 输入异常（超限、非有限值或时间戳未递增），累计拒绝 %ld 帧",
                                est_->stats().imu_rejected);
        for (const auto& m : lq) est_->add_lio(m.t, m.x, m.y, m.yaw, m.valid);
    }

    void apply_v4l2_controls() {
        if (v4l2_ctrls_.empty()) return;
        std::string cmd = "v4l2-ctl -d '" + device_ + "'";
        std::size_t s = 0;
        while (s < v4l2_ctrls_.size()) {
            std::size_t e = v4l2_ctrls_.find(',', s);
            if (e == std::string::npos) e = v4l2_ctrls_.size();
            const std::string kv = v4l2_ctrls_.substr(s, e - s);
            // 只允许 名字=数字，防止参数里塞 shell
            const auto eq = kv.find('=');
            bool ok = eq != std::string::npos && eq > 0;
            for (std::size_t i = 0; ok && i < kv.size(); ++i)
                ok = std::isalnum(static_cast<unsigned char>(kv[i])) || kv[i] == '_' || kv[i] == '=' || kv[i] == '-';
            if (ok) cmd += " -c " + kv;
            else RCLCPP_WARN(get_logger(), "v4l2_controls 里 '%s' 格式不对，跳过", kv.c_str());
            s = e + 1;
        }
        if (std::system((cmd + " > /dev/null 2>&1").c_str()) != 0)
            RCLCPP_WARN(get_logger(), "设置相机参数失败：%s", cmd.c_str());
    }

    void capture_loop() {
        while (running_ && rclcpp::ok()) {
            cv::VideoCapture cap(device_, cv::CAP_V4L2);
            if (!cap.isOpened()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "打不开相机 %s，2s 后重试", device_.c_str());
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }
            cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
            cap.set(cv::CAP_PROP_FRAME_WIDTH, width_);
            cap.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
            cap.set(cv::CAP_PROP_FPS, fps_);
            cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
            apply_v4l2_controls();
            RCLCPP_INFO(get_logger(), "相机已打开 %.0fx%.0f@%.0f", cap.get(cv::CAP_PROP_FRAME_WIDTH),
                        cap.get(cv::CAP_PROP_FRAME_HEIGHT), cap.get(cv::CAP_PROP_FPS));
            int fails = 0;
            cv::Mat bgr;
            while (running_ && rclcpp::ok()) {
                if (!cap.read(bgr) || bgr.empty()) {
                    if (++fails > 30) break;
                    continue;
                }
                fails = 0;
                Frame f;
                f.t = now().seconds() - cam_latency_;
                cv::cvtColor(bgr, f.gray, cv::COLOR_BGR2GRAY);
                f.bgr = bgr;
                {
                    std::lock_guard<std::mutex> lk(frame_mu_);
                    frames_.push_back(std::move(f));
                    while (frames_.size() > 3) {   // 处理不过来：丢最老的（帧间位移变大，KLT 金字塔兜着）
                        frames_.pop_front();
                        ++dropped_;
                    }
                }
                frame_cv_.notify_one();
                ++captured_;
            }
            RCLCPP_WARN(get_logger(), "相机读帧失败，重开");
        }
    }

    void process_loop() {
        while (running_ && rclcpp::ok()) {
            Frame f;
            {
                std::unique_lock<std::mutex> lk(frame_mu_);
                frame_cv_.wait_for(lk, std::chrono::milliseconds(200), [this] { return !frames_.empty() || !running_; });
                if (frames_.empty()) continue;
                f = std::move(frames_.front());
                frames_.pop_front();
            }
            if (reset_requested_.exchange(false)) {
                std::lock_guard<std::mutex> lk(est_mu_);
                { std::lock_guard<std::mutex> lk2(imu_mu_); imu_q_.clear(); }
                est_->reset();
                frontend_->reset();
            }
            const auto t0 = std::chrono::steady_clock::now();
            const auto& feats = frontend_->track(f.gray);
            const double fe_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            // IMU 要到这一帧之后才能预积分：最多等 50ms
            for (int i = 0; i < 10 && imu_latest_.load() < f.t; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            gtsam::NavState nav;
            gtsam::imuBias::ConstantBias bias;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lk(est_mu_);
                drain_imu();
                est_->set_still(still_.load());
                if (est_->add_frame(f.t, feats)) {
                    // 关键帧：在跟踪点上算 ORB 描述子，给回环用（class_id 记下标，compute 会删掉太靠边的点）
                    std::vector<cv::KeyPoint> kps;
                    for (std::size_t i = 0; i < feats.size(); ++i)
                        kps.emplace_back(feats[i].px, 31.f, -1.f, 0.f, 0, static_cast<int>(i));
                    cv::Mat desc;
                    orb_->compute(f.gray, kps, desc);
                    std::vector<int64_t> ids;
                    for (const auto& kp : kps) ids.push_back(feats[kp.class_id].id);
                    if (est_->attach_descriptors(ids, desc)) {
                        const auto& ls = est_->loop_stats();
                        RCLCPP_INFO(get_logger(), "局部回环修正：(%+.3f, %+.3f) m、%+.2f°，内点 %d，库 %zu 帧",
                                    ls.last_dx, ls.last_dy, ls.last_dyaw_deg, ls.last_inliers, est_->loop_db_size());
                    }
                }
                // /fusion_odom（IMU 推到这一帧，3D）只在有人订阅时算；导航那路下面单独发
                ok = est_->latest(f.t, nav, &bias);
                if (nav_output_) {
                    // 导航输出：最新关键帧 + lio 从关键帧到现在的相对运动（lio 帧间平滑；加速度计推 0.5s 就歪、
                    // 下一个关键帧又拉回来，11-01 实测最大一步 25cm）。拿不到 lio 才退回 IMU 推
                    gtsam::NavState kf;
                    double t_kf = 0.0;
                    if (est_->latest_kf(kf, t_kf)) {
                        const gtsam::Vector3 wb = est_->latest_gyro() - bias.gyroscope();
                        gtsam::Pose2 d;
                        double t_l = 0.0;
                        // lio 晚到 ~0.1s，t_l 可能比关键帧还早一点：相对运动是负的，照样能用
                        if (est_->lio_delta(t_kf, f.t, d, t_l) && t_l >= t_kf - 0.5) {
                            const double yk = kf.pose().rotation().yaw(), c = std::cos(yk), sn = std::sin(yk);
                            const P2 v{kf.pose().x() + c * d.x() - sn * d.y(), kf.pose().y() + sn * d.x() + c * d.y(),
                                       std::remainder(yk + d.theta(), 2 * M_PI)};
                            const gtsam::Vector3 vb = kf.pose().rotation().unrotate(kf.v());
                            publish_nav(t_l, v, {vb.x(), vb.y(), kf.pose().rotation().rotate(wb).z()},
                                        est_->stats().resets);
                        } else {
                            gtsam::NavState nn;
                            const double tn = est_->imu_latest();
                            if (est_->latest(tn, nn)) {
                                const gtsam::Vector3 vb = nn.pose().rotation().unrotate(nn.v());
                                publish_nav(tn, {nn.pose().x(), nn.pose().y(), nn.pose().rotation().yaw()},
                                            {vb.x(), vb.y(), nn.pose().rotation().rotate(wb).z()}, est_->stats().resets);
                            }
                        }
                    }
                }
                std::lock_guard<std::mutex> lk2(stat_mu_);
                cache_.es = est_->stats();
                cache_.ls = est_->loop_stats();
                cache_.db = est_->loop_db_size();
                cache_.running = est_->state() == vio::Estimator::State::kRunning;
                cache_.why = est_->reason();
                cache_.ok = ok;
                cache_.nav = nav;
                cache_.bias = bias;
            }
            {
                std::lock_guard<std::mutex> lk(stat_mu_);
                fe_ms_ = 0.9 * fe_ms_ + 0.1 * fe_ms;
                fe_stats_ = frontend_->stats();
                ++processed_;
            }
            if (ok && odom_pub_->get_subscription_count() > 0) publish_odom(f.t, nav);
            maybe_publish_image(f);
        }
    }

    // 平面位姿：x y yaw
    struct P2 { double x = 0, y = 0, yaw = 0; };
    static P2 compose(const P2& a, const P2& b) {
        const double c = std::cos(a.yaw), s = std::sin(a.yaw);
        return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, std::remainder(a.yaw + b.yaw, 2 * M_PI)};
    }
    static P2 inverse(const P2& a) {
        const double c = std::cos(a.yaw), s = std::sin(a.yaw);
        return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), -a.yaw};
    }

    // 调用时持有 est_mu_（只碰 nav_ 开头的成员，nav_mu_ 保护）。v：VIO 世界系平面位姿，tw：车体系 vx vy wz
    void publish_nav(double t, const P2& v, const std::array<double, 3>& tw, long resets) {
        std::lock_guard<std::mutex> lk(nav_mu_);
        if (!nav_have_ || resets != nav_resets_) {
            // 第一次 / 重新初始化之后：让新的 VIO 起点接在上次发出去的位姿上
            nav_off_ = compose(nav_last_, inverse(v));
            nav_resets_ = resets;
            if (nav_have_) RCLCPP_WARN(get_logger(), "VIO 重新初始化：导航位姿从 (%.2f, %.2f) 接着走", nav_last_.x, nav_last_.y);
            nav_have_ = true;
        }
        if (t <= nav_last_t_) return;   // 时间戳只往前走（TF 不收旧数据）
        const P2 p = compose(nav_off_, v);
        nav_last_ = p;
        nav_last_t_ = t;
        nav_last_v_ = tw;
        nav_last_wall_ = now().seconds();
        send_nav(t, p, nav_last_v_);
    }

    void send_nav(double t, const P2& p, const std::array<double, 3>& tw) {
        nav_msgs::msg::Odometry o;
        o.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
        o.header.frame_id = nav_frame_;
        o.child_frame_id = nav_base_;
        o.pose.pose.position.x = p.x;
        o.pose.pose.position.y = p.y;
        o.pose.pose.orientation.z = std::sin(p.yaw / 2);
        o.pose.pose.orientation.w = std::cos(p.yaw / 2);
        o.twist.twist.linear.x = tw[0];
        o.twist.twist.linear.y = tw[1];
        o.twist.twist.angular.z = tw[2];
        nav_pub_->publish(o);
        if (tf_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header = o.header;
            tf.child_frame_id = nav_base_;
            tf.transform.translation.x = p.x;
            tf.transform.translation.y = p.y;
            tf.transform.rotation = o.pose.pose.orientation;
            tf_->sendTransform(tf);
        }
    }

    // VIO 没在出结果（等静止初始化、相机断了）：0.3s 没发过就按当前时间重发最后的位姿、速度 0，TF 不断
    void nav_keepalive() {
        std::lock_guard<std::mutex> lk(nav_mu_);
        const double now_s = now().seconds();
        if (nav_last_wall_ > 0 && now_s - nav_last_wall_ < 0.3) return;
        nav_last_wall_ = now_s;
        nav_last_t_ = std::max(now_s, nav_last_t_ + 1e-3);
        nav_last_v_ = {0, 0, 0};
        send_nav(nav_last_t_, nav_last_, nav_last_v_);
    }

    void publish_odom(double t, const gtsam::NavState& nav) {
        nav_msgs::msg::Odometry o;
        o.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
        o.header.frame_id = frame_id_;
        o.child_frame_id = child_id_;
        const auto p = nav.pose().translation();
        const auto q = nav.pose().rotation().toQuaternion();
        o.pose.pose.position.x = p.x();
        o.pose.pose.position.y = p.y();
        o.pose.pose.position.z = p.z();
        o.pose.pose.orientation.w = q.w();
        o.pose.pose.orientation.x = q.x();
        o.pose.pose.orientation.y = q.y();
        o.pose.pose.orientation.z = q.z();
        const gtsam::Vector3 vb = nav.pose().rotation().unrotate(nav.v());   // ROS 约定 twist 在 child 系
        o.twist.twist.linear.x = vb.x();
        o.twist.twist.linear.y = vb.y();
        o.twist.twist.linear.z = vb.z();
        odom_pub_->publish(o);
    }

    void maybe_publish_image(const Frame& f) {
        const auto t = std::chrono::steady_clock::now();
        if (img_pub_->get_subscription_count() == 0 || t - last_img_ < std::chrono::milliseconds(200)) return;
        last_img_ = t;
        cv::Mat img = f.bgr.clone();
        for (const auto& ft : frontend_->features()) {
            const cv::Scalar col = ft.age >= 10 ? cv::Scalar(0, 255, 0) : ft.age >= 3 ? cv::Scalar(0, 255, 255)
                                                                                     : cv::Scalar(0, 0, 255);
            cv::circle(img, ft.px, 3, col, -1);
        }
        const auto& s = frontend_->stats();
        char buf[160];
        std::snprintf(buf, sizeof(buf), "pts %d fb-%d ransac-%d new %d par %.1fpx", s.n, s.fb_drop, s.ransac_drop,
                      s.added, s.parallax);
        cv::putText(img, buf, {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 0}, 3);
        cv::putText(img, buf, {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 255, 255}, 1);
        sensor_msgs::msg::CompressedImage m;
        m.header.stamp = rclcpp::Time(static_cast<int64_t>(f.t * 1e9));
        m.header.frame_id = "vio_camera";
        m.format = "jpeg";
        cv::imencode(".jpg", img, m.data, {cv::IMWRITE_JPEG_QUALITY, 70});
        img_pub_->publish(m);
    }

    void publish_state() {
        vio::EstimatorStats es;
        const char* st;
        const char* why;
        gtsam::NavState nav;
        gtsam::imuBias::ConstantBias b;
        bool ok;
        vio::LoopStats ls;
        std::size_t db;
        {
            // 只读处理线程留下的缓存，不碰估计器的锁（不然优化时会卡住 executor，IMU 回调跟着丢数据）
            std::lock_guard<std::mutex> lk(stat_mu_);
            es = cache_.es;
            st = cache_.running ? "running" : "wait_still";
            why = cache_.why;
            ok = cache_.ok;
            nav = cache_.nav;
            b = cache_.bias;
            ls = cache_.ls;
            db = cache_.db;
        }
        long cap, proc, drop;
        double fe;
        vio::FrontendStats fs;
        {
            std::lock_guard<std::mutex> lk(stat_mu_);
            fs = fe_stats_;
            cap = captured_ - last_cap_;
            proc = processed_ - last_proc_;
            drop = dropped_;
            fe = fe_ms_;
            last_cap_ = captured_;
            last_proc_ = processed_;
        }
        const auto p = ok ? nav.pose().translation() : gtsam::Point3(0, 0, 0);
        const auto bg = b.gyroscope() * 180.0 / M_PI;
        const auto ba = b.accelerometer();
        char buf[2048];
        std::snprintf(buf, sizeof(buf),
                      "{\"state\": \"%s\", \"why\": \"%s\", \"cam_hz\": %ld, \"proc_hz\": %ld, \"dropped\": %ld, "
                      "\"pts\": %d, \"fb_drop\": %d, \"ransac_drop\": %d, \"parallax\": %.1f, \"frontend_ms\": %.1f, "
                      "\"keyframes\": %d, \"landmarks\": %d, \"new_lm\": %d, \"vis_factors\": %d, \"lio_factors\": %ld, "
                      "\"lio_dropped\": %ld, \"imu_rejected\": %ld, \"tri\": {\"ready\": %ld, \"few\": %ld, \"fail\": %ld, \"depth\": %ld, \"parallax\": %ld, "
                      "\"reproj\": %ld, \"err_med\": %.1f, \"ang_med\": %.2f}, \"solve_ms\": %.1f, "
                      "\"resets\": %ld, \"pos\": [%.3f, %.3f, %.3f], \"speed\": %.3f, "
                      "\"bias_g_dps\": [%.3f, %.3f, %.3f], \"bias_a\": [%.3f, %.3f, %.3f], "
                      "\"loop\": {\"db\": %zu, \"queries\": %ld, \"pnp_ok\": %ld, \"rejected\": %ld, \"applied\": %ld, "
                      "\"last\": [%.3f, %.3f, %.2f], \"inliers\": %d}}",
                      st, why, cap, proc, drop, fs.n, fs.fb_drop, fs.ransac_drop, fs.parallax, fe, es.keyframes,
                      es.landmarks, es.new_landmarks, es.vision_factors, es.lio_factors, es.lio_dropped, es.imu_rejected,
                      es.tri_ready, es.tri_few, es.tri_fail, es.tri_depth,
                      es.tri_parallax, es.tri_reproj, es.tri_err_med, es.tri_ang_med, es.solve_ms, es.resets, p.x(), p.y(), p.z(),
                      ok ? nav.v().norm() : 0.0, bg.x(), bg.y(), bg.z(), ba.x(), ba.y(), ba.z(), db, ls.queries,
                      ls.pnp_ok, ls.rejected, ls.applied, ls.last_dx, ls.last_dy, ls.last_dyaw_deg, ls.last_inliers);
        std_msgs::msg::String m;
        m.data = buf;
        state_pub_->publish(m);
    }

    std::string device_, v4l2_ctrls_, frame_id_, child_id_;
    bool nav_output_ = false, nav_publish_tf_ = true, nav_have_ = false;
    std::string nav_topic_, nav_frame_, nav_base_;
    std::mutex nav_mu_;
    P2 nav_off_, nav_last_;
    double nav_last_t_ = -1.0, nav_last_wall_ = -1.0;
    std::array<double, 3> nav_last_v_{0, 0, 0};
    long nav_resets_ = 0;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr nav_pub_;
    rclcpp::TimerBase::SharedPtr nav_timer_;
    int width_, height_, fps_;
    double cam_latency_;
    cv::Mat K_, D_;
    std::unique_ptr<vio::Frontend> frontend_;
    std::unique_ptr<vio::Estimator> est_;
    std::mutex est_mu_, frame_mu_, stat_mu_, imu_mu_;
    std::deque<ImuMsg> imu_q_;
    std::deque<LioMsg> lio_q_;
    std::atomic<double> imu_latest_{-1.0};
    std::atomic<bool> still_{false};
    Cache cache_;
    cv::Ptr<cv::ORB> orb_;
    std::condition_variable frame_cv_;
    std::deque<Frame> frames_;
    std::atomic<bool> running_{false};
    std::thread cam_thread_, proc_thread_;
    long captured_ = 0, processed_ = 0, dropped_ = 0, last_cap_ = 0, last_proc_ = 0;
    double fe_ms_ = 0.0;
    vio::FrontendStats fe_stats_;
    std::atomic<bool> reset_requested_{false};
    std::chrono::steady_clock::time_point last_img_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr img_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr still_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::TimerBase::SharedPtr state_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FusionOdomNode>());
    rclcpp::shutdown();
    return 0;
}
