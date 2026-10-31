// 微空 MicoVIO（USB CDC 串口，MicoLink 协议）
//   设备输出是 z 朝下的系（10-31 实测：左转 yaw 变负）。这里绕 x 转 180° 转成 ROS 约定（z 朝上、逆时针为正）：
//     y → -y，z → -z，yaw → -yaw，pitch → -pitch，roll 不变
//   /vio/yaw（Float32，度，ROS 约定，和 /robot/yaw 同格式）：只在跟踪且特征点 ≥ min_features 时发
//     10-31 实测每转 90° 和 lio/ekf 差 ≤ 7°，静止不漂；可以直接把 lio_ekf 的 yaw_topic 换过来对比
//   /vio_odom（nav_msgs/Odometry）：publish_odom 默认关。装得低（车动时地面移动太快），直走时位置、速度基本不动，
//     不能当里程计用；打开后也只当参考（坐标系和 lio 差一个常数 yaw）
//   /vio/state（String JSON，1Hz）：tracking、valid、特征点数、status、帧率、校验失败、丢包、延迟
//   都不发 TF、不进 EKF
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include "micolink.hpp"

namespace robot_bridge {

class VioNode : public rclcpp::Node {
public:
    explicit VioNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("vio_node", options)
    {
        device_   = declare_parameter<std::string>(
            "device", "/dev/serial/by-id/usb-MicoAir_MicoVIO_4fdb5d9202795825-if00");
        frame_id_ = declare_parameter<std::string>("frame_id", "vio_odom");
        child_id_ = declare_parameter<std::string>("child_frame_id", "vio_link");
        publish_odom_  = declare_parameter<bool>("publish_odom", false);
        min_features_  = static_cast<int>(declare_parameter<int64_t>("min_features", 30));

        pub_   = create_publisher<nav_msgs::msg::Odometry>("/vio_odom", 10);
        yaw_pub_ = create_publisher<std_msgs::msg::Float32>("/vio/yaw", 10);
        state_pub_ = create_publisher<std_msgs::msg::String>("/vio/state", rclcpp::QoS(1).transient_local());
        state_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_state(); });
        running_ = true;
        thread_ = std::thread([this] { loop(); });
        RCLCPP_INFO(get_logger(), "MicoVIO 串口 %s", device_.c_str());
    }

    ~VioNode() override {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }

private:
    int open_port() {
        const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY);
        if (fd < 0) return -1;
        termios t{};
        tcgetattr(fd, &t);
        cfmakeraw(&t);   // 也清掉 PARMRK：浏览器 Web Serial 会留下它，内核会把 0xFF 收成 FF FF
        t.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~CRTSCTS;
        cfsetispeed(&t, B115200);   // USB 虚拟串口，波特率只是名义值
        cfsetospeed(&t, B115200);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 1;          // read 最多等 0.1s
        tcsetattr(fd, TCSANOW, &t);
        tcflush(fd, TCIFLUSH);
        int bits = TIOCM_DTR | TIOCM_RTS;   // DTR 低时设备不输出
        ioctl(fd, TIOCMBIS, &bits);
        return fd;
    }

    void loop() {
        using clk = std::chrono::steady_clock;
        uint8_t buf[4096];
        while (running_ && rclcpp::ok()) {
            const int fd = open_port();
            if (fd < 0) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "打不开 %s: %s，2s 后重试",
                                     device_.c_str(), std::strerror(errno));
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }
            RCLCPP_INFO(get_logger(), "已打开 %s", device_.c_str());
            auto next_hb = clk::now();
            auto last_rx = clk::now();
            uint8_t hb_seq = 0;
            while (running_ && rclcpp::ok()) {
                if (clk::now() >= next_hb) {
                    const auto t_ms = static_cast<uint32_t>(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            clk::now().time_since_epoch()).count());
                    const auto hb = micolink::host_heartbeat(hb_seq++, t_ms);
                    if (::write(fd, hb.data(), hb.size()) < 0) break;
                    next_hb += std::chrono::seconds(1);
                }
                const ssize_t n = ::read(fd, buf, sizeof(buf));
                if (n < 0) {
                    if (errno == EINTR || errno == EAGAIN) continue;
                    RCLCPP_WARN(get_logger(), "读串口出错: %s，重开", std::strerror(errno));
                    break;
                }
                if (n == 0) {
                    if (clk::now() - last_rx > std::chrono::seconds(3)) {
                        RCLCPP_WARN(get_logger(), "3s 没收到数据，重开串口");
                        break;
                    }
                    continue;
                }
                last_rx = clk::now();
                const rclcpp::Time stamp = now();
                parser_.feed(buf, static_cast<std::size_t>(n),
                             [&](const micolink::Frame& f) { on_frame(f, stamp); });
            }
            ::close(fd);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }

    void on_frame(const micolink::Frame& f, const rclcpp::Time& stamp) {
        uint16_t st = 0;
        if (micolink::decode_status(f, st)) {
            std::lock_guard<std::mutex> lk(mu_);
            status_ = st;
            return;
        }
        micolink::Odom o;
        if (!micolink::decode_odom(f, o)) return;
        const bool valid = o.tracking() && o.features() >= min_features_;
        {
            std::lock_guard<std::mutex> lk(mu_);
            ++odom_count_;
            tracking_ = o.tracking();
            valid_ = valid;
            features_ = o.features();
            latency_ms_ = static_cast<int>(o.t_ms - o.t2_ms);
            std::memcpy(hdr_, o.hdr, 4);
        }
        if (!valid) return;

        const micolink::RosPose r = micolink::to_ros(o);
        std_msgs::msg::Float32 y;
        y.data = static_cast<float>(r.rpy[2] * 180.0 / M_PI);
        yaw_pub_->publish(y);
        if (!publish_odom_) return;

        nav_msgs::msg::Odometry m;
        // 设备时间戳和本机时钟没对齐：用收到的时刻，减去设备里 t_ms - t2_ms（图像到输出的延迟）
        m.header.stamp = stamp - rclcpp::Duration::from_nanoseconds(
                                     static_cast<int64_t>(o.t_ms - o.t2_ms) * 1000000LL);
        m.header.frame_id = frame_id_;
        m.child_frame_id = child_id_;
        m.pose.pose.position.x = r.pos[0];
        m.pose.pose.position.y = r.pos[1];
        m.pose.pose.position.z = r.pos[2];
        const double cr = std::cos(r.rpy[0] / 2), sr = std::sin(r.rpy[0] / 2);
        const double cp = std::cos(r.rpy[1] / 2), sp = std::sin(r.rpy[1] / 2);
        const double cy = std::cos(r.rpy[2] / 2), sy = std::sin(r.rpy[2] / 2);
        m.pose.pose.orientation.w = cr * cp * cy + sr * sp * sy;
        m.pose.pose.orientation.x = sr * cp * cy - cr * sp * sy;
        m.pose.pose.orientation.y = cr * sp * cy + sr * cp * sy;
        m.pose.pose.orientation.z = cr * cp * sy - sr * sp * cy;
        // 速度在世界系（设备原样转过来），没转到 child 系
        m.twist.twist.linear.x = r.vel[0];
        m.twist.twist.linear.y = r.vel[1];
        m.twist.twist.linear.z = r.vel[2];
        pub_->publish(m);
    }

    void publish_state() {
        std_msgs::msg::String s;
        std::lock_guard<std::mutex> lk(mu_);
        char hdr[16];
        std::snprintf(hdr, sizeof(hdr), "%02x %02x %02x %02x", hdr_[0], hdr_[1], hdr_[2], hdr_[3]);
        s.data = std::string("{\"tracking\": ") + (tracking_ ? "true" : "false") +
                 ", \"valid\": " + (valid_ ? "true" : "false") +
                 ", \"latency_ms\": " + std::to_string(latency_ms_) +
                 ", \"features\": " + std::to_string(features_) +
                 ", \"status\": " + std::to_string(status_) +
                 ", \"hz\": " + std::to_string(odom_count_ - last_count_) +
                 ", \"bad\": " + std::to_string(parser_.bad()) +
                 ", \"lost\": " + std::to_string(parser_.lost()) +
                 ", \"hdr\": \"" + hdr + "\"}";
        last_count_ = odom_count_;
        state_pub_->publish(s);
    }

    std::string device_, frame_id_, child_id_;
    bool publish_odom_ = false;
    int min_features_ = 30;
    micolink::Parser parser_;
    std::mutex mu_;
    bool tracking_ = false, valid_ = false;
    int features_ = 0, latency_ms_ = 0;
    uint16_t status_ = 0;
    uint8_t hdr_[4] = {0, 0, 0, 0};
    uint64_t odom_count_ = 0, last_count_ = 0;
    std::atomic<bool> running_{false};
    std::thread thread_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace robot_bridge

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<robot_bridge::VioNode>());
    rclcpp::shutdown();
    return 0;
}
