#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <iomanip>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

#include "robot_planner_mpc/astar_planner.hpp"
#include "robot_planner_mpc/grid_esdf_map.hpp"
#include "robot_planner_mpc/minco_s2.hpp"
#include "robot_planner_mpc/mpc_controller.hpp"
#include "robot_planner_mpc/recovery_manager.hpp"
#include "robot_planner_mpc/robot_footprint.hpp"
#include "robot_planner_mpc/track_skeleton.hpp"

namespace robot_planner_mpc {

namespace {

std::string expandHome(const std::string& path) {
  if (path.empty() || path[0] != '~') return path;
  const char* home = std::getenv("HOME");
  if (!home) return path;
  return std::string(home) + path.substr(1);
}

double yawFromQuat(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

std::string jsonEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    if (c == '"' || c == '\\') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

}  // namespace

class PlannerMpcNode : public rclcpp::Node {
public:
  PlannerMpcNode() : Node("planner_mpc_node") {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    const auto goal_topic = declare_parameter<std::string>("goal_topic", "/goal_pose");
    const auto cancel_topic = declare_parameter<std::string>("cancel_topic", "/planning/cancel");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/processing/odometry");
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", "/localization_gate/input_cmd_vel");
    const auto global_path_topic = declare_parameter<std::string>("global_path_topic", "/planning/global_path");
    const auto local_path_topic = declare_parameter<std::string>("local_path_topic", "/planning/local_path");
    const auto local_costmap_topic = declare_parameter<std::string>("local_costmap_topic", "/planning/local_costmap");
    const auto status_topic = declare_parameter<std::string>("status_topic", "/planning/goal_status");
    const auto debug_topic = declare_parameter<std::string>("debug_topic", "/planning/mpc_debug");
    const auto chassis_state_topic = declare_parameter<std::string>("chassis_state_topic", "/robot/chassis_state");
    adaptive_feedback_en_ = declare_parameter<bool>("adaptive_feedback_en", true);
    const auto map_yaml_raw = declare_parameter<std::string>("map_yaml_path", "");

    control_rate_ = declare_parameter<double>("control_rate", 20.0);
    scan_timeout_ = declare_parameter<double>("scan_timeout", 0.6);
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.22);
    blocked_timeout_ = declare_parameter<double>("blocked_timeout", 14.0);
    tight_detour_delay_ = declare_parameter<double>("tight_detour_delay", 1.5);
    local_esdf_half_size_ = declare_parameter<double>("local_esdf_half_size", 4.0);
    local_esdf_res_ = declare_parameter<double>("local_esdf_resolution", 0.05);
    local_obstacle_memory_s_ = declare_parameter<double>("local_obstacle_memory_s", 8.0);
    local_obstacle_raycast_clear_ = declare_parameter<bool>("local_obstacle_raycast_clear", true);

    const bool footprint_use_box = declare_parameter<bool>("footprint_use_box", true);
    const double footprint_front_x = declare_parameter<double>("footprint_front_x", 0.10);
    const double footprint_rear_x = declare_parameter<double>("footprint_rear_x", -0.30);
    const double footprint_half_width = declare_parameter<double>("footprint_half_width", 0.30);

    AStarConfig astar_cfg;
    astar_cfg.search_resolution = declare_parameter<double>("search_resolution", 0.15);
    astar_cfg.robot_radius = declare_parameter<double>("robot_radius", 0.30);
    astar_cfg.hard_margin = declare_parameter<double>("hard_margin", 0.14);
    astar_cfg.tight_margin = declare_parameter<double>("tight_margin", 0.08);
    astar_cfg.safe_distance = declare_parameter<double>("safe_distance", 0.65);
    astar_cfg.safe_margin = declare_parameter<double>("safe_margin", 0.38);
    astar_cfg.prune_extra_margin = declare_parameter<double>("prune_extra_margin", 0.06);
    astar_cfg.heading_change_penalty = declare_parameter<double>("heading_change_penalty", 0.22);
    astar_cfg.inplace_turn_penalty = declare_parameter<double>("inplace_turn_penalty", 0.55);
    if (footprint_use_box) {
      footprint_ = RobotFootprint::fromBox(footprint_front_x, footprint_rear_x, footprint_half_width);
      astar_cfg.use_custom_footprint = true;
      astar_cfg.footprint = footprint_;
    } else {
      footprint_ = RobotFootprint::fromCircle(astar_cfg.robot_radius);
      astar_cfg.use_custom_footprint = false;
      astar_cfg.footprint = footprint_;
    }
    astar_cfg.static_obstacle_penalty = declare_parameter<double>("static_obstacle_penalty", 80.0);
    astar_cfg.esdf_proximity_weight = declare_parameter<double>("esdf_proximity_weight", 4.5);
    astar_cfg.track_corridor_half_width = declare_parameter<double>("track_corridor_half_width", 0.75);
    astar_cfg.track_attraction_weight = declare_parameter<double>("track_attraction_weight", 18.0);
    astar_cfg.local_horizon_m = declare_parameter<double>("local_horizon_m", 6.5);
    astar_cfg.segment_length_m = declare_parameter<double>("segment_length_m", 0.65);
    astar_cfg.max_segments = declare_parameter<int>("max_segments", 12);
    astar_.setConfig(astar_cfg);

    const double v_max = declare_parameter<double>("v_max", 0.28);
    const double a_max = declare_parameter<double>("a_max", 0.45);
    const double a_dec = declare_parameter<double>("a_dec", 0.60);
    const double w_max = declare_parameter<double>("w_max", 0.75);
    const double alpha_max = declare_parameter<double>("alpha_max", 1.80);

    MincoS2Config minco_cfg;
    minco_cfg.v_max = v_max;
    minco_cfg.a_max = a_max;
    minco_cfg.w_max = w_max;
    minco_cfg.safe_dist = declare_parameter<double>("minco_safe_dist", 0.45);
    minco_cfg.use_custom_footprint = footprint_use_box;
    minco_cfg.footprint = footprint_;
    minco_cfg.safe_margin = declare_parameter<double>("minco_safe_margin", 0.18);
    minco_cfg.static_obs_weight_scale = declare_parameter<double>("minco_static_obs_scale", 0.15);
    minco_cfg.heading_eps = declare_parameter<double>("minco_heading_eps", 0.05);
    minco_cfg.rho_time = declare_parameter<double>("minco_rho_time", 0.20);
    minco_cfg.w_obs = declare_parameter<double>("minco_w_obs", 1500.0);
    minco_cfg.w_track = declare_parameter<double>("minco_w_track", 35.0);
    minco_cfg.w_vel = declare_parameter<double>("minco_w_vel", 2000.0);
    minco_cfg.w_acc = declare_parameter<double>("minco_w_acc", 1500.0);
    minco_cfg.w_omega = declare_parameter<double>("minco_w_omega", 800.0);
    minco_cfg.max_iterations = declare_parameter<int>("minco_max_iters", 80);
    minco_.setConfig(minco_cfg);

    MpcConfig mpc_cfg;
    mpc_cfg.horizon = declare_parameter<int>("mpc_horizon", 15);
    mpc_cfg.dt = declare_parameter<double>("mpc_dt", 0.05);
    mpc_cfg.q_x = declare_parameter<double>("mpc_q_x", 12.0);
    mpc_cfg.q_y = declare_parameter<double>("mpc_q_y", 24.0);
    mpc_cfg.q_yaw = declare_parameter<double>("mpc_q_yaw", 10.0);
    mpc_cfg.r_v = declare_parameter<double>("mpc_r_v", 1.5);
    mpc_cfg.r_w = declare_parameter<double>("mpc_r_w", 1.0);
    mpc_cfg.rd_v = declare_parameter<double>("mpc_rd_v", 4.0);
    mpc_cfg.rd_w = declare_parameter<double>("mpc_rd_w", 3.0);
    mpc_cfg.v_min = 0.0;
    mpc_cfg.v_max = v_max;
    mpc_cfg.w_max = w_max;
    mpc_cfg.a_max = a_max;
    mpc_cfg.a_dec = a_dec;
    mpc_cfg.alpha_max = alpha_max;
    mpc_cfg.tau_v = declare_parameter<double>("mpc_tau_v", 0.10);
    mpc_cfg.tau_w = declare_parameter<double>("mpc_tau_w", 0.08);
    mpc_.setConfig(mpc_cfg);

    turnaround_enter_rad_ = declare_parameter<double>("turnaround_enter_rad", 1.05);
    turnaround_exit_rad_ = declare_parameter<double>("turnaround_exit_rad", 0.22);
    turnaround_wz_ = declare_parameter<double>("turnaround_wz", 0.30);
    control_delay_s_ = std::clamp(declare_parameter<double>("control_delay_s", 0.25), 0.0, 0.50);
    base_v_max_ = v_max;
    base_a_max_ = a_max;
    base_w_max_ = w_max;
    base_tau_v_ = mpc_cfg.tau_v;
    base_tau_w_ = mpc_cfg.tau_w;

    RecoveryConfig rec_cfg;
    rec_cfg.backup_distance = declare_parameter<double>("backup_distance", 0.30);
    rec_cfg.backup_speed = declare_parameter<double>("backup_speed", 0.14);
    rec_cfg.backup_timeout = declare_parameter<double>("backup_timeout", 4.5);
    rec_cfg.backup_trigger_delay = declare_parameter<double>("backup_trigger_delay", 2.2);
    rec_cfg.stall_timeout = declare_parameter<double>("stall_timeout", 3.0);
    rec_cfg.stall_min_progress_m = declare_parameter<double>("stall_min_progress_m", 0.06);
    rec_cfg.max_attempts = declare_parameter<int>("backup_max_attempts", 2);
    rec_cfg.cooldown = declare_parameter<double>("backup_cooldown", 4.0);
    recovery_.setConfig(rec_cfg);

    const std::string map_yaml = expandHome(map_yaml_raw);
    const std::string tracks_json_param = expandHome(declare_parameter<std::string>("tracks_json_path", ""));
    track_mode_enabled_ = declare_parameter<bool>("track_mode_default", true);
    if (!map_yaml.empty()) {
      std::string err;
      if (map_.loadStaticMapYaml(map_yaml, &err)) {
        RCLCPP_INFO(get_logger(), "[自研规划MPC] 已加载静态先验图(仅作软代价): %s", map_yaml.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "[自研规划MPC] 静态先验图加载失败(%s)，将以纯实时激光ESDF模式运行", err.c_str());
      }
    }
    tracks_json_path_ = tracks_json_param;
    if (tracks_json_path_.empty() && !map_yaml.empty()) {
      tracks_json_path_ = (std::filesystem::path(map_yaml).parent_path() / "tracks.json").string();
    }
    if (!tracks_json_path_.empty()) {
      std::string terr;
      if (track_.loadFromJsonFile(tracks_json_path_, &terr)) {
        track_mode_enabled_ = track_.enabled();
        auto ac = astar_.config();
        ac.track_corridor_half_width = track_.corridorHalfWidth();
        astar_.setConfig(ac);
        RCLCPP_INFO(get_logger(),
                    "[自研规划MPC] 已加载先验轨道骨架: %s (%zu节点, %zu边, 轨道模式=%s, 走廊半宽=%.2fm)",
                    tracks_json_path_.c_str(), track_.nodes().size(), track_.edges().size(),
                    track_mode_enabled_ ? "开启" : "关闭", track_.corridorHalfWidth());
      }
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
    global_path_pub_ = create_publisher<nav_msgs::msg::Path>(global_path_topic, 10);
    local_path_pub_ = create_publisher<nav_msgs::msg::Path>(local_path_topic, 10);
    local_costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(local_costmap_topic, 1);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic, 10);
    debug_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(debug_topic, 10);

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic, 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { onGoal(*msg); });
    cancel_sub_ = create_subscription<std_msgs::msg::Empty>(
        cancel_topic, 10, [this](const std_msgs::msg::Empty::SharedPtr) { onCancel(); });
    auto track_mode_qos = rclcpp::QoS(1).transient_local().reliable();
    track_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/planning/track_mode", track_mode_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          const bool next = msg->data;
          if (next != track_mode_enabled_) {
            track_mode_enabled_ = next;
            track_.setEnabled(next);
            RCLCPP_INFO(get_logger(), "[自研规划MPC] 切换规划模式 -> %s",
                        track_mode_enabled_ ? "轨道强吸附模式" : "自由规划模式");
            if (has_goal_) {
              has_traj_ = false;
              blocked_since_ = -1.0;
            }
          }
        });
    tracks_reload_sub_ = create_subscription<std_msgs::msg::Empty>(
        "/planning/tracks_reload", 10,
        [this](const std_msgs::msg::Empty::SharedPtr) { reloadTrackSkeleton(true); });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { onScan(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          updateMeasuredVelocity(*msg);
        });
    chassis_state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        chassis_state_topic, 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          onChassisState(*msg);
        });

    const auto ctrl_period = std::chrono::duration<double>(1.0 / std::max(5.0, control_rate_));
    control_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(ctrl_period),
        [this]() { controlStep(); });

    map_reload_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {
      std::string err;
      if (map_.reloadIfModified(&err)) {
        RCLCPP_INFO(get_logger(), "[自研规划MPC] 检测到 map.pgm 局部更新，已热重载静态软先验图");
      }
      reloadTrackSkeleton(false);
    });

    RCLCPP_INFO(
        get_logger(),
        "[自研规划MPC] 已启动（A*+静态ESDF+局部ESDF+MINCO多圆盘优化+LTV-MPC），"
        "v_max=%.2f a_max=%.2f w_max=%.2f 包络=[前%+.2f,后%+.2f,宽%.2f]m(%zu盘) 硬裕度=%.2fm",
        v_max, a_max, w_max, footprint_.frontX(), footprint_.rearX(),
        2.0 * footprint_.halfWidth(), footprint_.disks().size(), astar_cfg.hard_margin);
  }

private:
  double monoNow() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool lookupRobotPose(double& x, double& y, double& yaw) {
    try {
      const auto tf = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      const auto& q = tf.transform.rotation;
      yaw = yawFromQuat(q.x, q.y, q.z, q.w);
      return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  // 将里程计子坐标系（通常为 imu_link）速度按刚体杆臂公式换算到旋转中心 base_frame_：
  //   v_base = R_base_child * v_child - omega_base x r_base_child
  // 平面差速底盘取水平杆臂 (r_x, r_y) 与绕 Z 角速度 wz，消除原地旋转时的虚假线速度
  void updateMeasuredVelocity(const nav_msgs::msg::Odometry& msg) {
    const Eigen::Vector3d v_child(
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z);
    const Eigen::Vector3d w_child(
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z);
    const std::string child_frame =
        msg.child_frame_id.empty() ? std::string("imu_link") : msg.child_frame_id;

    if (child_frame == base_frame_) {
      meas_v_ = v_child.x();
      meas_w_ = w_child.z();
      return;
    }

    if (!odom_lever_cached_ || odom_lever_frame_ != child_frame) {
      try {
        const auto tf = tf_buffer_->lookupTransform(base_frame_, child_frame, tf2::TimePointZero);
        const auto& t = tf.transform.translation;
        const auto& q = tf.transform.rotation;
        Eigen::Quaterniond q_bc(q.w, q.x, q.y, q.z);
        if (q_bc.norm() > 1e-6) {
          q_bc.normalize();
          odom_lever_R_ = q_bc.toRotationMatrix();
        } else {
          odom_lever_R_ = Eigen::Matrix3d::Identity();
        }
        odom_lever_xy_ = Eigen::Vector2d(t.x, t.y);
        odom_lever_frame_ = child_frame;
        odom_lever_cached_ = true;
        RCLCPP_INFO(
            get_logger(),
            "[自研规划MPC] 已启用速度杆臂补偿 (%s -> %s): 水平杆臂 r=(%+.3f, %+.3f)m",
            child_frame.c_str(), base_frame_.c_str(), odom_lever_xy_.x(), odom_lever_xy_.y());
      } catch (const tf2::TransformException&) {
        meas_v_ = v_child.x();
        meas_w_ = w_child.z();
        return;
      }
    }

    const Eigen::Vector3d v_base = odom_lever_R_ * v_child;
    const Eigen::Vector3d w_base = odom_lever_R_ * w_child;
    meas_v_ = v_base.x() + w_base.z() * odom_lever_xy_.y();
    meas_w_ = w_base.z();
  }

  // 接收 robot_bridge 快慢双层 6D EKF 发布的实时状态与能力边界（16 字段固定协议）
  void onChassisState(const std_msgs::msg::Float64MultiArray& msg) {
    if (msg.data.size() < 16) return;
    for (size_t i = 0; i < 16; ++i) {
      if (!std::isfinite(msg.data[i])) return;
    }
    ekf_v_hat_     = msg.data[0];
    ekf_w_hat_     = msg.data[1];
    ekf_a_hat_     = msg.data[2];
    ekf_dv_        = std::clamp(msg.data[3], -0.14, 0.14);
    ekf_dw_        = std::clamp(msg.data[4], -0.35, 0.35);
    ekf_td_v_      = std::clamp(msg.data[5], 0.08, 0.40);
    ekf_td_w_      = std::clamp(msg.data[6], 0.08, 0.35);
    ekf_tau_v_     = std::clamp(msg.data[7], 0.05, 0.40);
    ekf_tau_w_     = std::clamp(msg.data[8], 0.04, 0.30);
    ekf_v_max_eff_ = msg.data[9];
    ekf_w_max_eff_ = msg.data[10];
    ekf_a_max_eff_ = msg.data[11];
    ekf_health_    = (msg.data[15] > 0.5);
    last_ekf_mono_ = monoNow();
  }

  bool isEkfFresh(double t_mono) const {
    return adaptive_feedback_en_ && ekf_health_ && last_ekf_mono_ > 0.0 && (t_mono - last_ekf_mono_) < 0.6;
  }

  // 根据 6D EKF + 慢层在线能力边界，同步刷新 MINCO 与 MPC 的可达速度/加速度/滞后约束（绝不超 YAML 安全天花板）
  void syncAdaptiveLimits(double t_mono, double& eff_v_max, double& eff_w_max, double& eff_a_max) {
    eff_v_max = base_v_max_;
    eff_w_max = base_w_max_;
    eff_a_max = base_a_max_;
    double eff_tau_v = base_tau_v_;
    double eff_tau_w = base_tau_w_;
    if (isEkfFresh(t_mono)) {
      eff_v_max = std::clamp(std::min(base_v_max_, ekf_v_max_eff_), 0.65 * base_v_max_, base_v_max_);
      eff_w_max = std::clamp(std::min(base_w_max_, ekf_w_max_eff_), 0.65 * base_w_max_, base_w_max_);
      eff_a_max = std::clamp(std::min(base_a_max_, ekf_a_max_eff_), 0.65 * base_a_max_, base_a_max_);
      eff_tau_v = std::clamp(ekf_tau_v_, 0.05, 0.35);
      // 角速度前馈仍保持保守，避免在延迟下放大甩头
      eff_tau_w = std::clamp(base_tau_w_ > 1e-4 ? ekf_tau_w_ : 0.0, 0.0, 0.15);
    }
    auto mc = minco_.config();
    mc.v_max = eff_v_max;
    mc.a_max = eff_a_max;
    mc.w_max = eff_w_max;
    minco_.setConfig(mc);

    auto pc = mpc_.config();
    pc.v_max = eff_v_max;
    pc.a_max = eff_a_max;
    pc.w_max = eff_w_max;
    pc.tau_v = eff_tau_v;
    pc.tau_w = eff_tau_w;
    mpc_.setConfig(pc);
  }

  void publishStatus(const std::string& state, const Eigen::Vector2d* goal,
                     const std::string& reason = "") {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    oss << "{\"state\":\"" << jsonEscape(state) << "\"";
    if (goal) {
      oss << ",\"goal_x\":" << goal->x() << ",\"goal_y\":" << goal->y();
    }
    if (!reason.empty()) {
      oss << ",\"reason\":\"" << jsonEscape(reason) << "\"";
    }
    oss << "}";
    std_msgs::msg::String msg;
    msg.data = oss.str();
    status_pub_->publish(msg);
  }

  void publishStopAndClear(bool hard_zero) {
    if (hard_zero) {
      cmd_v_ = 0.0;
      cmd_w_ = 0.0;
    } else {
      const double dt = 1.0 / std::max(5.0, control_rate_);
      const double dv = mpc_.config().a_dec * dt;
      const double dw = mpc_.config().alpha_max * dt;
      cmd_v_ = (std::abs(cmd_v_) <= dv) ? 0.0 : (cmd_v_ - std::copysign(dv, cmd_v_));
      cmd_w_ = (std::abs(cmd_w_) <= dw) ? 0.0 : (cmd_w_ - std::copysign(dw, cmd_w_));
    }
    geometry_msgs::msg::Twist tw;
    tw.linear.x = cmd_v_;
    tw.angular.z = cmd_w_;
    cmd_pub_->publish(tw);
  }

  void publishGlobalPath(const std::vector<Eigen::Vector2d>& pts,
                         const std::vector<double>& yaws = {}) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = global_frame_;
    msg.header.stamp = now();
    for (size_t i = 0; i < pts.size(); ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = pts[i].x();
      ps.pose.position.y = pts[i].y();
      double yaw = 0.0;
      if (i < yaws.size() && std::isfinite(yaws[i])) {
        yaw = yaws[i];
      } else if (i + 1 < pts.size()) {
        const Eigen::Vector2d d = pts[i + 1] - pts[i];
        if (d.norm() > 1e-4) yaw = std::atan2(d.y(), d.x());
      } else if (i > 0) {
        const Eigen::Vector2d d = pts[i] - pts[i - 1];
        if (d.norm() > 1e-4) yaw = std::atan2(d.y(), d.x());
      }
      ps.pose.orientation.z = std::sin(yaw * 0.5);
      ps.pose.orientation.w = std::cos(yaw * 0.5);
      msg.poses.push_back(ps);
    }
    global_path_pub_->publish(msg);
  }

  void publishMincoLocalPath(const CubicTrajectory& traj) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = global_frame_;
    msg.header.stamp = now();
    if (!traj.empty()) {
      const double T = traj.totalDuration();
      const double step = 0.10;
      for (double t = 0.0; t <= T + 1e-6; t += step) {
        const auto s = traj.evaluate(std::min(t, T));
        geometry_msgs::msg::PoseStamped ps;
        ps.header = msg.header;
        ps.pose.position.x = s.pos.x();
        ps.pose.position.y = s.pos.y();
        ps.pose.orientation.z = std::sin(s.yaw * 0.5);
        ps.pose.orientation.w = std::cos(s.yaw * 0.5);
        msg.poses.push_back(ps);
      }
    }
    local_path_pub_->publish(msg);
  }

  void maybePublishLocalCostmap(double t_mono) {
    if (!map_.hasLocalEsdf() || (t_mono - last_costmap_pub_) < 0.25) return;
    last_costmap_pub_ = t_mono;
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = global_frame_;
    grid.header.stamp = now();
    grid.info.resolution = static_cast<float>(map_.localResolution());
    grid.info.width = static_cast<uint32_t>(map_.localWidth());
    grid.info.height = static_cast<uint32_t>(map_.localHeight());
    grid.info.origin.position.x = map_.localOriginX();
    grid.info.origin.position.y = map_.localOriginY();
    grid.info.origin.orientation.w = 1.0;
    const auto& occ = map_.localOccupancy();
    grid.data.resize(occ.size());
    for (size_t i = 0; i < occ.size(); ++i) {
      grid.data[i] = occ[i] ? 100 : 0;
    }
    local_costmap_pub_->publish(grid);
  }

  void onScan(const sensor_msgs::msg::LaserScan& scan) {
    last_scan_mono_ = monoNow();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (!lookupRobotPose(rx, ry, ryaw)) return;

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(global_frame_, scan.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException&) {
      return;
    }

    const double tx = tf.transform.translation.x;
    const double ty = tf.transform.translation.y;
    const auto& q = tf.transform.rotation;
    const double syaw = yawFromQuat(q.x, q.y, q.z, q.w);
    const double cs = std::cos(syaw);
    const double sn = std::sin(syaw);

    std::vector<Eigen::Vector2d> obs_world;
    std::vector<Eigen::Vector2d> free_ray_ends;
    obs_world.reserve(scan.ranges.size());
    if (local_obstacle_raycast_clear_) {
      free_ray_ends.reserve(scan.ranges.size());
    }
    const double max_obs_r = local_esdf_half_size_ + 0.5;
    const double max_clear_r = local_esdf_half_size_ + 0.2;
    constexpr double kClearBeforeHitMargin = 0.14;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      // Mid-70 侧方/后方盲区在 /scan 中为 +inf 或 NaN：直接跳过，绝不做射线清除
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double ca = std::cos(a);
      const double sa = std::sin(a);
      if (r <= max_obs_r) {
        const double lx = r * ca;
        const double ly = r * sa;
        obs_world.emplace_back(tx + cs * lx - sn * ly, ty + sn * lx + cs * ly);
        if (local_obstacle_raycast_clear_ && r > 0.25) {
          const double rc = r - kClearBeforeHitMargin;
          const double fx = rc * ca;
          const double fy = rc * sa;
          free_ray_ends.emplace_back(tx + cs * fx - sn * fy, ty + sn * fx + cs * fy);
        }
      } else if (local_obstacle_raycast_clear_) {
        // 实测命中远处墙体（有限值）：视场内本射线穿过局部窗口的部分确认空闲
        const double fx = max_clear_r * ca;
        const double fy = max_clear_r * sa;
        free_ray_ends.emplace_back(tx + cs * fx - sn * fy, ty + sn * fx + cs * fy);
      }
    }

    map_.updateLocalScanPointsWithMemory(
        Eigen::Vector2d(rx, ry),
        Eigen::Vector2d(tx, ty),
        obs_world,
        free_ray_ends,
        last_scan_mono_,
        local_obstacle_memory_s_,
        local_esdf_half_size_,
        local_esdf_res_);
    maybePublishLocalCostmap(last_scan_mono_);
  }

  void onGoal(const geometry_msgs::msg::PoseStamped& msg) {
    if (!msg.header.frame_id.empty() && msg.header.frame_id != global_frame_) {
      RCLCPP_WARN(get_logger(), "[自研规划MPC] 忽略非 %s 坐标系目标: %s",
                  global_frame_.c_str(), msg.header.frame_id.c_str());
      return;
    }
    has_goal_ = true;
    goal_xy_ = Eigen::Vector2d(msg.pose.position.x, msg.pose.position.y);
    has_traj_ = false;
    traj_t_cursor_ = 0.0;
    blocked_frames_ = 0;
    turnaround_active_ = false;
    turnaround_spin_sign_ = 0.0;
    turnaround_start_mono_ = -1.0;
    blocked_since_ = -1.0;
    needs_stop_flush_ = false;
    mpc_.reset();
    recovery_.resetAll();

    RCLCPP_INFO(get_logger(), "[自研规划MPC] 收到新导航目标 -> (%.2f, %.2f)", goal_xy_.x(), goal_xy_.y());
    publishStatus("tracking", &goal_xy_);
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (lookupRobotPose(rx, ry, ryaw)) {
      replanFrom(Eigen::Vector2d(rx, ry), ryaw, false);
    }
  }

  void onCancel() {
    const bool had = has_goal_;
    const Eigen::Vector2d prev = goal_xy_;
    has_goal_ = false;
    has_traj_ = false;
    traj_t_cursor_ = 0.0;
    blocked_frames_ = 0;
    turnaround_active_ = false;
    turnaround_spin_sign_ = 0.0;
    turnaround_start_mono_ = -1.0;
    blocked_since_ = -1.0;
    needs_stop_flush_ = true;
    mpc_.reset();
    recovery_.resetAll();
    publishGlobalPath({});
    publishMincoLocalPath(CubicTrajectory());
    RCLCPP_INFO(get_logger(), "[自研规划MPC] 收到取消指令，平缓刹停并释放底盘控制权");
    if (had) {
      publishStatus("canceled", &prev, "canceled by request");
    }
  }

  bool isRearBlocked(const Eigen::Vector2d& rpos, double ryaw) const {
    if (!map_.hasLocalEsdf() && !map_.hasStaticEsdf()) return false;
    const double cy = std::cos(ryaw);
    const double sy = std::sin(ryaw);
    const Eigen::Vector2d back_dir(-cy, -sy);
    auto in_local = [&](double x, double y) { return map_.isInLocalEsdf(x, y); };
    auto query_local = [&](double x, double y) { return map_.queryDistance(x, y); };
    auto in_static = [&](double x, double y) { return map_.isInStaticMap(x, y); };
    auto query_static = [&](double x, double y) { return map_.queryStaticDistance(x, y); };
    constexpr double kRearSafetyMargin = 0.08;
    for (double d = 0.06; d <= 0.42; d += 0.08) {
      const Eigen::Vector2d p = rpos + d * back_dir;
      if (map_.hasLocalEsdf() &&
          !footprint_.isCollisionFree(p, cy, sy, kRearSafetyMargin, in_local, query_local)) {
        return true;
      }
      // Mid-70 正后方为视场盲区：同步查静态地图 ESDF 防止车尾倒退顶到后方静态墙
      if (map_.hasStaticEsdf() && !map_.isClearedByLiveRay(p.x(), p.y()) &&
          !footprint_.isCollisionFree(p, cy, sy, 0.06, in_static, query_static)) {
        return true;
      }
    }
    return false;
  }

  // 检查原地对齐航向时接下来 15°~30° 旋转是否会立即扫碰实测近障（避免 60° 过度保守预测把宽走廊误判死锁）
  bool isTurnaroundSweepSafe(const Eigen::Vector2d& rpos, double ryaw, double dir_sign) const {
    if (!map_.hasLocalEsdf()) return true;
    auto in_local = [&](double x, double y) { return map_.isInLocalEsdf(x, y); };
    auto query_local = [&](double x, double y) { return map_.queryDistance(x, y); };
    constexpr double kSpinGuardMargin = 0.01;
    for (int step = 1; step <= 2; ++step) {
      const double yaw_test = ryaw + dir_sign * (static_cast<double>(step) * 0.26);  // 15°, 30°
      const double cy = std::cos(yaw_test);
      const double sy = std::sin(yaw_test);
      if (!footprint_.isCollisionFree(rpos, cy, sy, kSpinGuardMargin, in_local, query_local)) {
        return false;
      }
    }
    return true;
  }

  void enterBackupRecovery(const Eigen::Vector2d& rpos, double t_mono, const char* reason) {
    if (!recovery_.startBackup(rpos, t_mono, reason)) return;
    has_traj_ = false;
    traj_t_cursor_ = 0.0;
    blocked_frames_ = 0;
    turnaround_active_ = false;
    turnaround_spin_sign_ = 0.0;
    turnaround_start_mono_ = -1.0;
    mpc_.reset();
    RCLCPP_WARN(get_logger(),
                "[自研规划MPC] 触发脱困机制(%s)：直线后退 %.2fm (第 %d/%d 次)",
                reason, recovery_.backupDistance(), recovery_.attempts(),
                recovery_.config().max_attempts);
  }

  // 在轨迹局部前向窗口内做空间最近点投影，避免底盘滞后导致墙钟索引超前引发虚假偏差与频繁重规划
  double projectTimeOnTrajectory(const Eigen::Vector2d& rpos, double t_hint) const {
    if (!has_traj_ || traj_.empty()) return 0.0;
    const double T = traj_.totalDuration();
    const double t_lo = std::clamp(t_hint, 0.0, T);
    const double t_hi = std::min(T, t_lo + 1.8);
    double best_t = t_lo;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (double t = t_lo; t <= t_hi + 1e-6; t += 0.05) {
      const double tc = std::min(t, T);
      const double d2 = (traj_.evaluate(tc).pos - rpos).squaredNorm();
      if (d2 < best_d2) {
        best_d2 = d2;
        best_t = tc;
      }
    }
    return best_t;
  }

  bool trajectoryBlockedAhead(double t_now) const {
    if (!has_traj_ || traj_.empty() || !map_.hasLocalEsdf()) return false;
    // 与规划门槛拉开充分滞回（仅当实测障碍逼近车身 3cm 内、真有擦碰风险时才触发重规划，
    // 避免刚规划完的好轨迹被雷达微抖误判受阻陷入重规划死循环）
    const double check_margin = used_tight_margin_ ? 0.02 : 0.035;
    auto in_local = [&](double x, double y) { return map_.isInLocalEsdf(x, y); };
    auto query_local = [&](double x, double y) { return map_.queryDistance(x, y); };
    const double T = traj_.totalDuration();
    const double t_end = std::min(T, t_now + 2.8);
    double last_yaw = 0.0;
    for (double t = t_now + 0.25; t <= t_end; t += 0.10) {
      const auto s = traj_.evaluate(t, last_yaw);
      last_yaw = s.yaw;
      if (!footprint_.isCollisionFree(
              s.pos, std::cos(s.yaw), std::sin(s.yaw), check_margin, in_local, query_local)) {
        return true;
      }
    }
    return false;
  }

  void reloadTrackSkeleton(bool force) {
    if (tracks_json_path_.empty()) return;
    std::string terr;
    const bool reloaded = force ? track_.loadFromJsonFile(tracks_json_path_, &terr)
                                : track_.reloadIfModified(&terr);
    if (reloaded) {
      track_mode_enabled_ = track_.enabled();
      auto ac = astar_.config();
      ac.track_corridor_half_width = track_.corridorHalfWidth();
      astar_.setConfig(ac);
      RCLCPP_INFO(get_logger(),
                  "[自研规划MPC] 已热重载先验轨道骨架: %zu节点, %zu边, 模式=%s, 走廊半宽=%.2fm",
                  track_.nodes().size(), track_.edges().size(),
                  track_mode_enabled_ ? "轨道" : "自由", track_.corridorHalfWidth());
      if (has_goal_) {
        has_traj_ = false;
      }
    }
  }

  bool replanFrom(const Eigen::Vector2d& robot_pos, double robot_yaw, bool allow_tight) {
    const auto t0 = std::chrono::steady_clock::now();

    std::vector<Eigen::Vector2d> track_guide;
    std::vector<Eigen::Vector2d> local_track_guide;
    bool using_track = false;
    if (track_mode_enabled_ && track_.hasEdges()) {
      if (track_.planGuidePolyline(robot_pos, goal_xy_, track_guide, 0.25) &&
          track_guide.size() >= 2) {
        using_track = true;
        // 仅截取滚动视界内的局部轨道供 MINCO 弹性回轨，保持 <1ms 极低 CPU 占用
        const double max_arc = astar_.config().local_horizon_m + 1.5;
        double arc = 0.0;
        local_track_guide.push_back(track_guide.front());
        for (size_t i = 1; i < track_guide.size(); ++i) {
          arc += (track_guide[i] - track_guide[i - 1]).norm();
          local_track_guide.push_back(track_guide[i]);
          if (arc >= max_arc) break;
        }
      }
    }

    const auto astar_res = astar_.plan(
        map_, robot_pos, goal_xy_, allow_tight, robot_yaw,
        using_track ? &track_guide : nullptr);
    if (!astar_res.success || astar_res.waypoints.size() < 2) {
      return false;
    }

    // 规划前刷新实时能力上限（电量/载重变化时 MINCO 自动收紧可达速度与加速度，避免生成跟不上的轨迹）
    const double t_plan_now = monoNow();
    double eff_v_max = base_v_max_, eff_w_max = base_w_max_, eff_a_max = base_a_max_;
    syncAdaptiveLimits(t_plan_now, eff_v_max, eff_w_max, eff_a_max);

    // 起始速度：优先使用 6D EKF 干净真实车速 v_hat（回退 cmd_v_）；
    // 若路径首段与当前车头夹角 >=30°，车体会先原地对齐航向，
    // 此时必须沿路径切向给温和初速，严禁把反向/侧向车头速度喂进 MINCO 导致开头甩出大回钩 (^)！
    const double raw_v0 = isEkfFresh(t_plan_now) ? ekf_v_hat_ : cmd_v_;
    const double v0_mag = std::clamp(raw_v0, 0.0, mpc_.config().v_max);
    Eigen::Vector2d start_vel = Eigen::Vector2d::Zero();
    const Eigen::Vector2d d0 = astar_res.waypoints[1] - astar_res.waypoints[0];
    if (d0.norm() > 1e-3) {
      const Eigen::Vector2d dir0 = d0.normalized();
      const double path_yaw = std::atan2(dir0.y(), dir0.x());
      const double diff = DifferentialMpcController::wrapAngle(path_yaw - robot_yaw);
      if (std::abs(diff) < 0.52 && v0_mag >= 0.05) {
        const double vel_yaw = DifferentialMpcController::wrapAngle(robot_yaw + 0.5 * diff);
        start_vel = Eigen::Vector2d(v0_mag * std::cos(vel_yaw), v0_mag * std::sin(vel_yaw));
      } else {
        start_vel = 0.08 * dir0;
      }
    }

    Eigen::Vector2d end_vel = Eigen::Vector2d::Zero();
    if (!astar_res.reaches_final_goal && astar_res.waypoints.size() >= 2) {
      const Eigen::Vector2d dend =
          astar_res.waypoints.back() - astar_res.waypoints[astar_res.waypoints.size() - 2];
      if (dend.norm() > 1e-3) {
        end_vel = (0.75 * mpc_.config().v_max) * dend.normalized();
      }
    }

    CubicTrajectory new_traj;
    if (!minco_.optimize(
            map_, astar_res.waypoints, start_vel, end_vel, new_traj,
            (using_track && local_track_guide.size() >= 2) ? &local_track_guide : nullptr)) {
      return false;
    }

    traj_ = std::move(new_traj);
    traj_start_mono_ = monoNow();
    traj_t_cursor_ = 0.0;
    blocked_frames_ = 0;
    has_traj_ = true;
    reaches_final_goal_ = astar_res.reaches_final_goal;
    used_tight_margin_ = astar_res.used_tight_margin;
    last_replan_mono_ = traj_start_mono_;

    publishGlobalPath(astar_res.raw_path, astar_res.raw_yaws);
    publishMincoLocalPath(traj_);

    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    RCLCPP_INFO(
        get_logger(),
        "[自研规划MPC] %s A*+MINCO三次优化完成: %d段 总时长=%.2fs 耗时=%.1fms%s",
        using_track ? "[轨道模式]" : "[自由模式]",
        traj_.numPieces(), traj_.totalDuration(), ms,
        used_tight_margin_ ? " [紧凑绕障]" : "");
    return true;
  }

  void controlStep() {
    const double t_mono = monoNow();

    if (!has_goal_) {
      if (needs_stop_flush_) {
        publishStopAndClear(false);
        if (std::abs(cmd_v_) < 1e-3 && std::abs(cmd_w_) < 1e-3) {
          needs_stop_flush_ = false;
        }
      }
      return;
    }

    if (last_scan_mono_ <= 0.0 || (t_mono - last_scan_mono_) > scan_timeout_) {
      publishStopAndClear(false);
      return;
    }

    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (!lookupRobotPose(rx, ry, ryaw)) {
      publishStopAndClear(false);
      return;
    }
    const Eigen::Vector2d rpos(rx, ry);

    // 1. 到点判定（仅校验二维位置距离，不做终点 yaw 对齐；立即上报 arrived 便于巡逻无缝衔接下一点，
    //    若上层无后续目标则由 needs_stop_flush_ 在空闲周期平缓刹停）
    const double dist_to_goal = (goal_xy_ - rpos).norm();
    if (dist_to_goal <= goal_tolerance_) {
      const Eigen::Vector2d done_goal = goal_xy_;
      has_goal_ = false;
      has_traj_ = false;
      traj_t_cursor_ = 0.0;
      blocked_frames_ = 0;
      turnaround_active_ = false;
      blocked_since_ = -1.0;
      needs_stop_flush_ = true;
      mpc_.reset();
      recovery_.resetAll();
      publishGlobalPath({});
      publishMincoLocalPath(CubicTrajectory());
      RCLCPP_INFO(get_logger(), "[自研规划MPC] 已到达目标点 (%.2f, %.2f) (无终点yaw对齐，dist=%.2fm)",
                  done_goal.x(), done_goal.y(), dist_to_goal);
      publishStatus("arrived", &done_goal, "arrived");
      return;
    }

    // 1.5 脱困后退状态执行（直线后退 0.30m，带后方 ESDF 安全检测与超时保护）
    if (recovery_.isBackingUp()) {
      double traveled = 0.0;
      const bool rear_obs = isRearBlocked(rpos, ryaw);
      const auto fin = recovery_.stepBackup(rpos, t_mono, rear_obs, traveled);
      if (fin != BackupFinishReason::kNone) {
        publishStopAndClear(true);
        blocked_since_ = -1.0;
        const char* fin_desc = (fin == BackupFinishReason::kDistanceReached)
                                   ? "已退满目标距离"
                                   : (fin == BackupFinishReason::kRearObstacle ? "后方检测障碍提前停止"
                                                                               : "后退超时停止");
        RCLCPP_INFO(get_logger(), "[自研规划MPC] 脱困后退结束(%s, 实退=%.2fm)，立即重新规划绕行路径",
                    fin_desc, traveled);
        replanFrom(rpos, ryaw, false);
        return;
      }
      cmd_v_ = -recovery_.backupSpeed();
      cmd_w_ = 0.0;
      geometry_msgs::msg::Twist tw;
      tw.linear.x = cmd_v_;
      tw.angular.z = cmd_w_;
      cmd_pub_->publish(tw);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 800,
                           "[自研规划MPC] 脱困后退中: %.2f/%.2fm (v=%.2f m/s)",
                           traveled, recovery_.backupDistance(), cmd_v_);
      return;
    }

    // 2. 用空间投影进度替代死板墙钟索引，判断是否有真实避障/偏轨/滚动延伸需求
    if (has_traj_ && !traj_.empty()) {
      traj_t_cursor_ = projectTimeOnTrajectory(rpos, traj_t_cursor_);
    }
    const double t_traj = has_traj_ ? traj_t_cursor_ : 0.0;
    bool need_replan = !has_traj_;
    if (has_traj_ && !turnaround_active_) {
      const auto ref_now = traj_.evaluate(t_traj, ryaw);
      const double pos_err = (ref_now.pos - rpos).norm();
      const double rem_t = traj_.totalDuration() - t_traj;
      const double dist_to_anchor = (traj_.evaluate(traj_.totalDuration()).pos - rpos).norm();
      if (trajectoryBlockedAhead(t_traj)) {
        ++blocked_frames_;
      } else {
        blocked_frames_ = 0;
      }
      const double since_replan = t_mono - last_replan_mono_;
      if (blocked_frames_ >= 3 && since_replan >= 0.80) {
        need_replan = true;
      } else if (pos_err > 0.75 && since_replan >= 1.50) {
        need_replan = true;
      } else if (!reaches_final_goal_ && dist_to_anchor < 1.8 && since_replan >= 1.20) {
        need_replan = true;
      } else if (rem_t <= 0.15 && dist_to_goal > goal_tolerance_ && since_replan >= 1.20) {
        need_replan = true;
      }
    }

    if (need_replan) {
      const bool allow_tight =
          (blocked_since_ > 0.0 && (t_mono - blocked_since_) >= tight_detour_delay_);
      if (replanFrom(rpos, ryaw, allow_tight)) {
        if (!used_tight_margin_) {
          blocked_since_ = -1.0;
        }
      } else {
        if (blocked_since_ < 0.0) {
          blocked_since_ = t_mono;
          RCLCPP_WARN(get_logger(), "[自研规划MPC] 实时激光检测到通道受阻，等待 %.1fs 后尝试紧凑绕障...",
                      tight_detour_delay_);
        }
        const double blocked_dur = t_mono - blocked_since_;
        if (recovery_.shouldTriggerOnBlocked(blocked_dur, t_mono)) {
          enterBackupRecovery(rpos, t_mono, "实时激光通道受阻");
          return;
        }
        if (blocked_dur >= blocked_timeout_) {
          const Eigen::Vector2d fail_goal = goal_xy_;
          publishStopAndClear(true);
          has_goal_ = false;
          has_traj_ = false;
          traj_t_cursor_ = 0.0;
          blocked_frames_ = 0;
          turnaround_active_ = false;
          blocked_since_ = -1.0;
          needs_stop_flush_ = false;
          mpc_.reset();
          recovery_.resetAll();
          RCLCPP_WARN(get_logger(), "[自研规划MPC] 抵近实时感知确认目标四周封死满 %.1fs，安全刹停",
                      blocked_timeout_);
          publishStatus("blocked_timeout", &fail_goal, "real-time scan blocked");
          return;
        }
        publishStopAndClear(false);
        return;
      }
    }

    if (!has_traj_ || traj_.empty()) {
      publishStopAndClear(false);
      return;
    }

    // 2.8 纯延迟状态前向预测（Smith Predictor + 6D EKF 在线延迟/加速度前推）：
    // 优先使用 6D EKF 干净低延迟速度 (v_hat, w_hat, a_hat) 与在线辨识纯延迟 (t_d_v, t_d_w)；
    // 若未接入 /robot/chassis_state，无缝回退到实测与指令融合前推
    const bool ekf_ok = isEkfFresh(t_mono);
    double eff_v_max = base_v_max_, eff_w_max = base_w_max_, eff_a_max = base_a_max_;
    syncAdaptiveLimits(t_mono, eff_v_max, eff_w_max, eff_a_max);
    const double delay_v = ekf_ok ? ekf_td_v_ : control_delay_s_;
    const double delay_w = ekf_ok ? ekf_td_w_ : control_delay_s_;
    const double v_eff = ekf_ok
                             ? std::clamp(ekf_v_hat_ + 0.5 * ekf_a_hat_ * delay_v, -0.5, eff_v_max)
                             : (0.65 * meas_v_ + 0.35 * cmd_v_);
    const double w_eff = ekf_ok ? ekf_w_hat_ : (0.65 * meas_w_ + 0.35 * cmd_w_);
    const double pred_yaw = DifferentialMpcController::wrapAngle(ryaw + w_eff * delay_w);
    const double mid_yaw = DifferentialMpcController::wrapAngle(ryaw + 0.5 * w_eff * delay_w);
    const double pred_x = rx + v_eff * std::cos(mid_yaw) * delay_v;
    const double pred_y = ry + v_eff * std::sin(mid_yaw) * delay_v;
    const Eigen::Vector2d pred_pos(pred_x, pred_y);

    // 3. 检查路径前向方向与车头夹角：>60° 时先原地对准航向到 <13° 再起步前行，并用预测航向提前收手防甩过头
    const double t_cur = std::clamp(traj_t_cursor_, 0.0, traj_.totalDuration());
    // 沿轨迹向前找至少 0.45m 处的瞄准点，确保瞄准走廊主方向
    double t_aim = std::min(traj_.totalDuration(), t_cur + 1.2);
    for (double dt_s = 0.40; dt_s <= 2.5; dt_s += 0.15) {
      const double tc = std::min(traj_.totalDuration(), t_cur + dt_s);
      if ((traj_.evaluate(tc, pred_yaw).pos - pred_pos).norm() >= 0.45 || tc >= traj_.totalDuration() - 1e-6) {
        t_aim = tc;
        break;
      }
    }
    const auto look = traj_.evaluate(t_aim, pred_yaw);
    const Eigen::Vector2d to_look = look.pos - pred_pos;
    const double bearing_err_raw =
        (to_look.norm() > 0.12)
            ? DifferentialMpcController::wrapAngle(std::atan2(to_look.y(), to_look.x()) - ryaw)
            : DifferentialMpcController::wrapAngle(look.yaw - ryaw);
    const double bearing_err_pred =
        (to_look.norm() > 0.12)
            ? DifferentialMpcController::wrapAngle(std::atan2(to_look.y(), to_look.x()) - pred_yaw)
            : DifferentialMpcController::wrapAngle(look.yaw - pred_yaw);

    if (!turnaround_active_ &&
        std::abs(bearing_err_raw) > turnaround_enter_rad_ &&
        std::abs(bearing_err_pred) > turnaround_enter_rad_ * 0.85) {
      turnaround_active_ = true;
      turnaround_start_mono_ = t_mono;
      // 进入原地掉头时一次性锁定旋转方向，掉头完成前严禁反转（彻底消除狭窄走廊左右来回摇头死锁）
      const double pref_sign = (bearing_err_pred >= 0.0) ? 1.0 : -1.0;
      if (isTurnaroundSweepSafe(rpos, ryaw, pref_sign)) {
        turnaround_spin_sign_ = pref_sign;
      } else if (isTurnaroundSweepSafe(rpos, ryaw, -pref_sign)) {
        turnaround_spin_sign_ = -pref_sign;
      } else {
        turnaround_spin_sign_ = pref_sign;
      }
      RCLCPP_INFO(get_logger(), "[原地对齐Yaw] 进入原地掉头 (偏差=%.1f°)，锁定旋转方向=%s",
                  bearing_err_raw * 57.2957795, turnaround_spin_sign_ > 0.0 ? "左转(+)" : "右转(-)");
    } else if (turnaround_active_ && std::abs(bearing_err_pred) < turnaround_exit_rad_) {
      turnaround_active_ = false;
      turnaround_spin_sign_ = 0.0;
      turnaround_start_mono_ = -1.0;
      mpc_.reset();
      cmd_w_ = 0.0;
      // 对齐完成后直接从当前空间投影点切入，平滑起步
      traj_t_cursor_ = projectTimeOnTrajectory(rpos, traj_t_cursor_);
      RCLCPP_INFO(get_logger(), "[原地对齐Yaw] 预测已对准路径方向 (现=%.1f° 预=%.1f°)，提前收手切入直行 MPC",
                  bearing_err_raw * 57.2957795, bearing_err_pred * 57.2957795);
    }

    if (turnaround_active_) {
      recovery_.resetStallWatch();
      if (turnaround_spin_sign_ == 0.0) {
        turnaround_spin_sign_ = (bearing_err_pred >= 0.0) ? 1.0 : -1.0;
      }
      // 掉头超时保护（>9s 仍未完成）：优先后退腾空间，避免在极窄死角原地空转
      if (turnaround_start_mono_ > 0.0 && (t_mono - turnaround_start_mono_) > 9.0) {
        if (!isRearBlocked(rpos, ryaw) && recovery_.canTrigger(t_mono)) {
          enterBackupRecovery(rpos, t_mono, "原地对齐Yaw超时腾空间");
          return;
        }
        turnaround_start_mono_ = t_mono;
      }
      const double spin_sign = turnaround_spin_sign_;
      double spin_wz = turnaround_wz_;
      if (!isTurnaroundSweepSafe(rpos, ryaw, spin_sign)) {
        // 严禁在此处翻转 spin_sign 造成正反摇头！空间紧凑时仅在后方空旷才退一步，否则保持锁定方向低速完成转弯
        if (!isRearBlocked(rpos, ryaw) && recovery_.canTrigger(t_mono)) {
          enterBackupRecovery(rpos, t_mono, "原地对齐Yaw甩尾空间不足");
          return;
        }
        spin_wz = 0.26;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "[原地对齐Yaw] 走廊紧凑(偏差=%.1f°)，保持锁定方向以 %.2frad/s 稳步转完",
            bearing_err_pred * 57.2957795, spin_wz);
      }
      // 接近目标航向 (<40°) 时按预测误差比例减速，提前收手防止冲过头来回摆
      const double scale = std::clamp(std::abs(bearing_err_pred) / 0.70, 0.55, 1.0);
      cmd_v_ = 0.0;
      cmd_w_ = spin_sign * std::max(0.20, spin_wz * scale);
      geometry_msgs::msg::Twist tw;
      tw.linear.x = cmd_v_;
      tw.angular.z = cmd_w_;
      cmd_pub_->publish(tw);
      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "[原地对齐Yaw] 现=%.1f° 预=%.1f° -> w_cmd=%.2f (实测w=%.2f)",
          bearing_err_raw * 57.2957795, bearing_err_pred * 57.2957795, cmd_w_, meas_w_);
      return;
    }

    // 4. 无静差误差态 LTV-MPC 同步求解 (v, w) 追踪空间投影前瞻点 MINCO (p, v, a, yaw, w, alpha)
    // 使用延迟补偿后的预测位姿 (pred_x, pred_y, pred_yaw) 与 6D EKF 实时扰动 (d_v, d_w) 迭代收敛至零静差
    const double t_eval = std::min(traj_.totalDuration(), traj_t_cursor_ + 0.35 + delay_v);
    const double dist_v = ekf_ok ? ekf_dv_ : 0.0;
    const double dist_w = ekf_ok ? ekf_dw_ : 0.0;
    const auto mpc_out = mpc_.solve(traj_, t_eval, pred_x, pred_y, pred_yaw, cmd_v_, cmd_w_, dist_v, dist_w);

    cmd_v_ = mpc_out.v_cmd;
    // 角速度输出一阶低通阻尼 + 斜率限幅，彻底杜绝通信延迟下左右来回甩头
    const double dt_ctrl = 1.0 / std::max(5.0, control_rate_);
    const double max_dw = 0.65 * dt_ctrl;
    double target_w = 0.45 * mpc_out.w_cmd + 0.55 * cmd_w_;
    double filtered_w = cmd_w_ + std::clamp(target_w - cmd_w_, -max_dw, max_dw);
    if (cmd_v_ > 0.05 && std::abs(filtered_w) < 0.08 &&
        std::abs(mpc_out.err.y()) < 0.08 && std::abs(mpc_out.err.z()) < 0.12) {
      filtered_w = 0.0;
    }
    cmd_w_ = filtered_w;

    // 检测物理卡死（持续发前进速度但 3s 内既没位移也没转动）-> 触发 0.30m 脱困后退
    if (recovery_.updateProgressAndCheckStall(rpos, ryaw, cmd_v_, t_mono)) {
      enterBackupRecovery(rpos, t_mono, "物理卡死无进展");
      return;
    }

    geometry_msgs::msg::Twist tw;
    tw.linear.x = cmd_v_;
    tw.angular.z = cmd_w_;
    cmd_pub_->publish(tw);

    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[MPC跟踪] t=%.1f/%.1fs e=(%.2f,%.2fm,%.1f°) v=%.2f->%.2f(实%.2f) w=%.2f->%.2f(实%.2f) d=(%+.2f,%+.2f) td=%.2fs vmax=%.2f qp=%.2fms",
        t_eval, traj_.totalDuration(),
        mpc_out.err.x(), mpc_out.err.y(), mpc_out.err.z() * 57.2957795,
        mpc_out.v_ref, cmd_v_, ekf_ok ? ekf_v_hat_ : meas_v_,
        mpc_out.w_ref, cmd_w_, ekf_ok ? ekf_w_hat_ : meas_w_,
        dist_v, dist_w, delay_v, eff_v_max, mpc_out.solve_ms);

    if (debug_pub_->get_subscription_count() > 0) {
      std_msgs::msg::Float64MultiArray dbg;
      dbg.data = {mpc_out.v_ref, mpc_out.a_ref, mpc_out.w_ref,
                  cmd_v_, cmd_w_, ekf_ok ? ekf_v_hat_ : meas_v_, ekf_ok ? ekf_w_hat_ : meas_w_,
                  mpc_out.err.x(), mpc_out.err.y(), mpc_out.err.z(),
                  mpc_out.solve_ms, dist_v, dist_w, delay_v, delay_w, eff_v_max};
      debug_pub_->publish(dbg);
    }
  }

  std::string global_frame_;
  std::string base_frame_;
  double control_rate_ = 20.0;
  double scan_timeout_ = 0.6;
  double goal_tolerance_ = 0.22;
  double blocked_timeout_ = 14.0;
  double tight_detour_delay_ = 1.5;
  double local_esdf_half_size_ = 4.0;
  double local_esdf_res_ = 0.05;
  double local_obstacle_memory_s_ = 8.0;
  bool local_obstacle_raycast_clear_ = true;
  double turnaround_enter_rad_ = 1.05;
  double turnaround_exit_rad_ = 0.22;
  double turnaround_wz_ = 0.30;
  double control_delay_s_ = 0.25;

  RobotFootprint footprint_;
  GridEsdfMap map_;
  TrackSkeleton track_;
  std::string tracks_json_path_;
  bool track_mode_enabled_ = true;
  AStarPlanner astar_;
  MincoS2Optimizer minco_;
  DifferentialMpcController mpc_;
  RecoveryManager recovery_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr track_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr tracks_reload_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr chassis_state_sub_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr map_reload_timer_;

  bool has_goal_ = false;
  Eigen::Vector2d goal_xy_ = Eigen::Vector2d::Zero();
  bool has_traj_ = false;
  CubicTrajectory traj_;
  double traj_start_mono_ = 0.0;
  double traj_t_cursor_ = 0.0;
  int blocked_frames_ = 0;
  bool reaches_final_goal_ = false;
  bool used_tight_margin_ = false;
  bool turnaround_active_ = false;
  double turnaround_spin_sign_ = 0.0;
  double turnaround_start_mono_ = -1.0;
  bool needs_stop_flush_ = false;
  double blocked_since_ = -1.0;
  double last_replan_mono_ = 0.0;
  double last_scan_mono_ = -1.0;
  double last_costmap_pub_ = 0.0;

  double cmd_v_ = 0.0;
  double cmd_w_ = 0.0;
  double meas_v_ = 0.0;
  double meas_w_ = 0.0;
  bool adaptive_feedback_en_ = true;
  double base_v_max_ = 0.28;
  double base_a_max_ = 0.45;
  double base_w_max_ = 0.34;
  double base_tau_v_ = 0.15;
  double base_tau_w_ = 0.0;
  double ekf_v_hat_ = 0.0;
  double ekf_w_hat_ = 0.0;
  double ekf_a_hat_ = 0.0;
  double ekf_dv_ = 0.0;
  double ekf_dw_ = 0.0;
  double ekf_td_v_ = 0.25;
  double ekf_td_w_ = 0.18;
  double ekf_tau_v_ = 0.14;
  double ekf_tau_w_ = 0.09;
  double ekf_v_max_eff_ = 0.40;
  double ekf_w_max_eff_ = 1.40;
  double ekf_a_max_eff_ = 0.45;
  bool ekf_health_ = false;
  double last_ekf_mono_ = -1.0;
  bool odom_lever_cached_ = false;
  std::string odom_lever_frame_;
  Eigen::Matrix3d odom_lever_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector2d odom_lever_xy_ = Eigen::Vector2d::Zero();
};

}  // namespace robot_planner_mpc

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_planner_mpc::PlannerMpcNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
