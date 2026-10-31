// 因子图里程计节点：/lio_odom + /robot/imu（陀螺 z）+ /vio/yaw + /imu_odom/still → /fg_odom
//   和 lio_ekf_node 并行跑，只做对比：不发 TF，Nav2 还用 /lio_ekf_odom
//   /fg/state（String JSON，1Hz）：零偏、VIO 偏差 / 段数、因子数、求解耗时
//   服务 /fg_odom/reset（Trigger）：清空重来
#include <mutex>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "fg_odom.hpp"

namespace {
double sec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
double yaw_of(const geometry_msgs::msg::Quaternion& q) {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class FgOdomNode : public rclcpp::Node {
public:
    FgOdomNode() : Node("fg_odom_node") {
        fg_odom::Params p;
        p.lag              = declare_parameter("lag", p.lag);
        p.lio_sigma_xy     = declare_parameter("lio_sigma_xy", p.lio_sigma_xy);
        p.lio_sigma_yaw    = declare_parameter("lio_sigma_yaw", p.lio_sigma_yaw);
        p.lio_rej_sigma_xy = declare_parameter("lio_rej_sigma_xy", p.lio_rej_sigma_xy);
        p.gyro_noise       = declare_parameter("gyro_noise", p.gyro_noise);
        p.gyro_scale       = declare_parameter("gyro_scale", p.gyro_scale);
        p.bias_rw          = declare_parameter("bias_rw", p.bias_rw);
        p.bias_prior       = declare_parameter("bias_prior", p.bias_prior);
        p.vio_sigma_yaw    = declare_parameter("vio_sigma_yaw", p.vio_sigma_yaw);
        p.vio_huber        = declare_parameter("vio_huber", p.vio_huber);
        p.vio_gap          = declare_parameter("vio_gap", p.vio_gap);
        p.vio_max_dt       = declare_parameter("vio_max_dt", p.vio_max_dt);
        p.zupt_sigma_xy    = declare_parameter("zupt_sigma_xy", p.zupt_sigma_xy);
        p.zupt_sigma_yaw   = declare_parameter("zupt_sigma_yaw", p.zupt_sigma_yaw);
        p.use_gyro         = declare_parameter("use_gyro", p.use_gyro);
        p.use_vio          = declare_parameter("use_vio", p.use_vio);
        p.use_zupt         = declare_parameter("use_zupt", p.use_zupt);
        odom_frame_ = declare_parameter<std::string>("odom_frame", "lio_odom");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
        fg_ = std::make_unique<fg_odom::FgOdom>(p);

        pub_ = create_publisher<nav_msgs::msg::Odometry>("/fg_odom", 10);
        state_pub_ = create_publisher<std_msgs::msg::String>("/fg/state", 10);

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/robot/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::SharedPtr m) {
                std::lock_guard<std::mutex> lk(mu_);
                fg_->add_gyro(sec(m->header.stamp), m->angular_velocity.z);
            });
        vio_sub_ = create_subscription<std_msgs::msg::Float32>(
            "/vio/yaw", 10, [this](std_msgs::msg::Float32::SharedPtr m) {
                std::lock_guard<std::mutex> lk(mu_);
                // /vio/yaw 只有度数没时间戳：用收到的时刻（vio_node 已经扣过设备延迟才发，这里再差几 ms）
                fg_->add_vio(now().seconds(), m->data * M_PI / 180.0);
            });
        still_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/imu_odom/still", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::Bool::SharedPtr m) {
                std::lock_guard<std::mutex> lk(mu_);
                fg_->set_still(now().seconds(), m->data);
            });
        lio_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/lio_odom", rclcpp::QoS(10).best_effort(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
                on_lio(*m);
            });
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "/fg_odom/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                std::lock_guard<std::mutex> lk(mu_);
                fg_->reset();
                have_prev_ = false;
                res->success = true;
                res->message = "已清空";
            });
        timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_state(); });
        RCLCPP_INFO(get_logger(), "因子图里程计：lio + 陀螺%s + VIO yaw%s + ZUPT%s，滑窗 %.1fs",
                    p.use_gyro ? "" : "(关)", p.use_vio ? "" : "(关)", p.use_zupt ? "" : "(关)", p.lag);
    }

private:
    void on_lio(const nav_msgs::msg::Odometry& m) {
        const double t = sec(m.header.stamp);
        const gtsam::Pose2 lio(m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation));
        const bool valid = m.pose.covariance[0] < 1.0;   // lio_slam_node 被拒帧标 1e6
        std::lock_guard<std::mutex> lk(mu_);
        bool ok = false;
        try {
            ok = fg_->add_lio(t, lio, valid);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "因子图求解出错，重来: %s", e.what());
            fg_->reset();
            have_prev_ = false;
            return;
        }
        if (!ok) return;
        const gtsam::Pose2 cur = fg_->pose();
        nav_msgs::msg::Odometry o;
        o.header.stamp = m.header.stamp;
        o.header.frame_id = odom_frame_;
        o.child_frame_id = base_frame_;
        o.pose.pose.position.x = cur.x();
        o.pose.pose.position.y = cur.y();
        o.pose.pose.orientation.z = std::sin(cur.theta() / 2);
        o.pose.pose.orientation.w = std::cos(cur.theta() / 2);
        if (have_prev_ && t > prev_t_) {
            const gtsam::Pose2 d = prev_.between(cur);   // 车体系帧间位移
            o.twist.twist.linear.x = d.x() / (t - prev_t_);
            o.twist.twist.linear.y = d.y() / (t - prev_t_);
        }
        o.twist.twist.angular.z = fg_->rate();
        pub_->publish(o);
        prev_ = cur;
        prev_t_ = t;
        have_prev_ = true;
    }

    void publish_state() {
        std::lock_guard<std::mutex> lk(mu_);
        const auto& s = fg_->stats();
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "{\"nodes\": %ld, \"bias_dps\": %.4f, \"vio_offset_deg\": %.2f, \"vio_sessions\": %d, "
                      "\"vio_factors\": %ld, \"zupt_factors\": %ld, \"lio_rejected\": %ld, \"solve_ms\": %.2f, "
                      "\"yaw_deg\": %.2f}",
                      s.nodes, fg_->bias() * 180 / M_PI, fg_->vio_offset() * 180 / M_PI, s.vio_sessions,
                      s.vio_factors, s.zupt_factors, s.lio_rejected, s.solve_ms,
                      fg_->pose().theta() * 180 / M_PI);
        std_msgs::msg::String m;
        m.data = buf;
        state_pub_->publish(m);
    }

    std::mutex mu_;
    std::unique_ptr<fg_odom::FgOdom> fg_;
    std::string odom_frame_, base_frame_;
    gtsam::Pose2 prev_;
    double prev_t_ = 0.0;
    bool have_prev_ = false;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr vio_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr still_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FgOdomNode>());
    rclcpp::shutdown();
    return 0;
}
