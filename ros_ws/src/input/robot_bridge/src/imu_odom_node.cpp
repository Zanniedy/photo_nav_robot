// /robot/imu → IMU 纯积分里程计 /imu_odom（nav_msgs/Odometry）。不发 TF、不进 EKF，只给对比和以后的因子图当参考
//   frame_id = imu_odom（开机标定时刻的 imu 位置、调水平后的世界系），child_frame_id = imu_link
//   imu_link 和 base_link 的 yaw 对应关系没标过（x 轴朝不朝车头不知道），位置方向只在 imu 自己的系里有意义
//   服务 /imu_odom/reset（std_srvs/Trigger）：重新静止标定、位置清零
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "imu_odom.hpp"

namespace robot_bridge {

class ImuOdomNode : public rclcpp::Node {
public:
    explicit ImuOdomNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("imu_odom_node", options)
    {
        ImuOdomParams p;
        p.calib_time  = declare_parameter("calib_time",  p.calib_time);
        p.calib_max_w = declare_parameter("calib_max_w", p.calib_max_w);
        p.kp          = declare_parameter("kp",          p.kp);
        p.kp_acc_gate = declare_parameter("kp_acc_gate", p.kp_acc_gate);
        p.still_w     = declare_parameter("still_w",     p.still_w);
        p.still_a     = declare_parameter("still_a",     p.still_a);
        p.still_tau   = declare_parameter("still_tau",   p.still_tau);
        p.zupt_hold   = declare_parameter("zupt_hold",   p.zupt_hold);
        p.bias_tau    = declare_parameter("bias_tau",    p.bias_tau);
        p.zupt        = declare_parameter("zupt",        p.zupt);
        odom_ = ImuOdom(p);
        frame_id_  = declare_parameter<std::string>("frame_id",       "imu_odom");
        child_id_  = declare_parameter<std::string>("child_frame_id", "imu_link");
        pub_div_   = std::max<int64_t>(1, declare_parameter<int64_t>("publish_div", 4));   // 200Hz / 4 = 50Hz

        pub_   = create_publisher<nav_msgs::msg::Odometry>("/imu_odom", 10);
        still_pub_ = create_publisher<std_msgs::msg::Bool>("/imu_odom/still", rclcpp::QoS(1).transient_local());
        sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/robot/imu", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::SharedPtr m) { on_imu(*m); });
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "/imu_odom/reset",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                odom_.reset();
                last_t_ = -1.0;
                RCLCPP_INFO(get_logger(), "reset：重新静止标定");
                res->success = true;
                res->message = "保持静止，标定完开始积分";
            });
        RCLCPP_INFO(get_logger(), "等 /robot/imu，开机先静止 %.1fs 标定", p.calib_time);
    }

private:
    void on_imu(const sensor_msgs::msg::Imu& m) {
        const double t = rclcpp::Time(m.header.stamp).seconds();
        const double dt = last_t_ < 0.0 ? 0.0 : t - last_t_;
        last_t_ = t;
        const bool was = odom_.ready();
        const bool ok = odom_.update({m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z},
                                     {m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z}, dt);
        if (!ok) return;
        if (!was) {
            const auto b = odom_.bias();
            const auto r = odom_.rpy();
            RCLCPP_INFO(get_logger(), "标定完：零偏 (%.3f, %.3f, %.3f)°/s，|g|=%.4f，倾角 roll %.2f° pitch %.2f°",
                        b[0] * 180 / M_PI, b[1] * 180 / M_PI, b[2] * 180 / M_PI, odom_.g(),
                        r[0] * 180 / M_PI, r[1] * 180 / M_PI);
        }
        if (odom_.still() != last_still_) {
            last_still_ = odom_.still();
            std_msgs::msg::Bool s;
            s.data = last_still_;
            still_pub_->publish(s);
        }
        if (++count_ % pub_div_) return;

        nav_msgs::msg::Odometry o;
        o.header.stamp = m.header.stamp;
        o.header.frame_id = frame_id_;
        o.child_frame_id = child_id_;
        const auto& p = odom_.pos();
        const auto& q = odom_.q();
        o.pose.pose.position.x = p[0];
        o.pose.pose.position.y = p[1];
        o.pose.pose.position.z = p[2];
        o.pose.pose.orientation.w = q[0];
        o.pose.pose.orientation.x = q[1];
        o.pose.pose.orientation.y = q[2];
        o.pose.pose.orientation.z = q[3];
        // twist 按 ROS 约定在 child 系：世界系速度转回机体系
        const auto vb = ImuOdom::rotate({q[0], -q[1], -q[2], -q[3]}, odom_.vel());
        o.twist.twist.linear.x = vb[0];
        o.twist.twist.linear.y = vb[1];
        o.twist.twist.linear.z = vb[2];
        const auto& w = odom_.w_body();
        o.twist.twist.angular.x = w[0];
        o.twist.twist.angular.y = w[1];
        o.twist.twist.angular.z = w[2];
        pub_->publish(o);
    }

    ImuOdom odom_;
    std::string frame_id_, child_id_;
    int64_t pub_div_ = 4, count_ = 0;
    double last_t_ = -1.0;
    bool last_still_ = false;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr still_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

}  // namespace robot_bridge

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<robot_bridge::ImuOdomNode>());
    rclcpp::shutdown();
    return 0;
}
