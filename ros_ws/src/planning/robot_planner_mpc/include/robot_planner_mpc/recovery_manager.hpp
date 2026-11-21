#pragma once

#include <Eigen/Core>
#include <cmath>

namespace robot_planner_mpc {

struct RecoveryConfig {
  double backup_distance = 0.30;        // 单次脱困后退目标距离 (m)
  double backup_speed = 0.14;           // 脱困直线后退速度幅值 (m/s)
  double backup_timeout = 4.5;          // 单次脱困安全超时 (s)
  double backup_trigger_delay = 2.2;    // 规划连续受阻触发脱困的等待时长 (s)
  double stall_timeout = 3.0;           // 发前进速度但无进展触发脱困的时长 (s)
  double stall_min_progress_m = 0.06;   // 判定有位移进展的最小位移 (m)
  double stall_min_yaw_rad = 0.20;      // 判定有转向进展的最小转角 (rad)
  double progress_reset_m = 0.40;       // 正常前行超过此距离则重置连续脱困次数
  int max_attempts = 2;                 // 同一受阻点最多连续尝试脱困次数
  double cooldown = 4.0;                // 两次脱困之间最小冷却时间 (s)
};

enum class BackupFinishReason {
  kNone,
  kDistanceReached,
  kRearObstacle,
  kTimeout,
};

// 脱困后退状态机（纯逻辑、无 ROS 依赖，便于单元测试）：
//   支持两种触发源：
//     1. 规划受阻：实时激光 ESDF 导致连续无解满 backup_trigger_delay
//     2. 物理卡死：持续下发前进指令但 3s 内无位移且无转向进展
//   触发后直线低速后退 backup_distance (0.30m)，若后方已观测到硬障碍或超时则提前安全终止。
class RecoveryManager {
public:
  explicit RecoveryManager(const RecoveryConfig& cfg = RecoveryConfig()) : cfg_(cfg) {}

  const RecoveryConfig& config() const { return cfg_; }
  void setConfig(const RecoveryConfig& cfg) { cfg_ = cfg; }

  void resetAll() {
    backup_active_ = false;
    attempts_ = 0;
    last_end_mono_ = -1e9;
    stall_initialized_ = false;
    progress_ref_initialized_ = false;
  }

  void resetStallWatch() { stall_initialized_ = false; }

  bool isBackingUp() const { return backup_active_; }
  int attempts() const { return attempts_; }
  double backupSpeed() const { return cfg_.backup_speed; }
  double backupDistance() const { return cfg_.backup_distance; }
  const char* triggerReason() const { return trigger_reason_; }

  bool canTrigger(double t_mono) const {
    if (backup_active_) return false;
    if (attempts_ >= cfg_.max_attempts) return false;
    if ((t_mono - last_end_mono_) < cfg_.cooldown) return false;
    return true;
  }

  // 在正常前进跟踪期间调用：检测物理卡死（发了前进指令但 3s 内既没位移也没转动）
  bool updateProgressAndCheckStall(const Eigen::Vector2d& rpos,
                                   double ryaw,
                                   double cmd_v,
                                   double t_mono) {
    if (!progress_ref_initialized_) {
      progress_ref_pos_ = rpos;
      progress_ref_initialized_ = true;
    } else if ((rpos - progress_ref_pos_).norm() >= cfg_.progress_reset_m) {
      progress_ref_pos_ = rpos;
      attempts_ = 0;
    }

    if (cmd_v < 0.08) {
      stall_initialized_ = false;
      return false;
    }

    if (!stall_initialized_) {
      stall_ref_pos_ = rpos;
      stall_ref_yaw_ = ryaw;
      stall_ref_mono_ = t_mono;
      stall_initialized_ = true;
      return false;
    }

    const double moved = (rpos - stall_ref_pos_).norm();
    const double dyaw = std::abs(std::atan2(std::sin(ryaw - stall_ref_yaw_),
                                            std::cos(ryaw - stall_ref_yaw_)));
    if (moved >= cfg_.stall_min_progress_m || dyaw >= cfg_.stall_min_yaw_rad) {
      stall_ref_pos_ = rpos;
      stall_ref_yaw_ = ryaw;
      stall_ref_mono_ = t_mono;
      return false;
    }

    return (t_mono - stall_ref_mono_) >= cfg_.stall_timeout && canTrigger(t_mono);
  }

  // 规划持续受阻时调用：检查是否达到脱困触发时长
  bool shouldTriggerOnBlocked(double blocked_duration, double t_mono) const {
    return blocked_duration >= cfg_.backup_trigger_delay && canTrigger(t_mono);
  }

  bool startBackup(const Eigen::Vector2d& rpos, double t_mono, const char* reason) {
    if (!canTrigger(t_mono)) return false;
    backup_active_ = true;
    backup_start_pos_ = rpos;
    backup_start_mono_ = t_mono;
    trigger_reason_ = reason ? reason : "blocked";
    ++attempts_;
    stall_initialized_ = false;
    return true;
  }

  // 后退执行步进：返回是否结束，若结束通过 out_traveled 返回实际后退距离
  BackupFinishReason stepBackup(const Eigen::Vector2d& rpos,
                                double t_mono,
                                bool rear_blocked,
                                double& out_traveled) {
    out_traveled = (rpos - backup_start_pos_).norm();
    if (!backup_active_) {
      return BackupFinishReason::kNone;
    }
    BackupFinishReason reason = BackupFinishReason::kNone;
    if (rear_blocked) {
      reason = BackupFinishReason::kRearObstacle;
    } else if (out_traveled >= cfg_.backup_distance) {
      reason = BackupFinishReason::kDistanceReached;
    } else if ((t_mono - backup_start_mono_) >= cfg_.backup_timeout) {
      reason = BackupFinishReason::kTimeout;
    }
    if (reason != BackupFinishReason::kNone) {
      backup_active_ = false;
      last_end_mono_ = t_mono;
      stall_initialized_ = false;
      progress_ref_pos_ = rpos;
      progress_ref_initialized_ = true;
    }
    return reason;
  }

private:
  RecoveryConfig cfg_;
  bool backup_active_ = false;
  int attempts_ = 0;
  double last_end_mono_ = -1e9;
  Eigen::Vector2d backup_start_pos_ = Eigen::Vector2d::Zero();
  double backup_start_mono_ = 0.0;
  const char* trigger_reason_ = "blocked";

  bool stall_initialized_ = false;
  Eigen::Vector2d stall_ref_pos_ = Eigen::Vector2d::Zero();
  double stall_ref_yaw_ = 0.0;
  double stall_ref_mono_ = 0.0;

  bool progress_ref_initialized_ = false;
  Eigen::Vector2d progress_ref_pos_ = Eigen::Vector2d::Zero();
};

}  // namespace robot_planner_mpc
