#include "robot_planner_mpc/recovery_manager.hpp"

#include <gtest/gtest.h>

using robot_planner_mpc::BackupFinishReason;
using robot_planner_mpc::RecoveryConfig;
using robot_planner_mpc::RecoveryManager;

TEST(RecoveryManager, TriggersOnBlockedAndCompletesExactBackupDistance) {
  RecoveryConfig cfg;
  cfg.backup_distance = 0.30;
  cfg.backup_trigger_delay = 2.2;
  cfg.max_attempts = 2;
  cfg.cooldown = 4.0;
  RecoveryManager rec(cfg);

  EXPECT_FALSE(rec.shouldTriggerOnBlocked(1.5, 10.0));
  EXPECT_TRUE(rec.shouldTriggerOnBlocked(2.3, 10.0));
  ASSERT_TRUE(rec.startBackup(Eigen::Vector2d(1.0, 2.0), 10.0, "规划受阻"));
  EXPECT_TRUE(rec.isBackingUp());
  EXPECT_EQ(rec.attempts(), 1);

  double traveled = 0.0;
  EXPECT_EQ(rec.stepBackup(Eigen::Vector2d(0.85, 2.0), 11.0, false, traveled),
            BackupFinishReason::kNone);
  EXPECT_NEAR(traveled, 0.15, 1e-6);

  EXPECT_EQ(rec.stepBackup(Eigen::Vector2d(0.69, 2.0), 12.2, false, traveled),
            BackupFinishReason::kDistanceReached);
  EXPECT_FALSE(rec.isBackingUp());
  EXPECT_GE(traveled, 0.30);

  // 冷却期内不能立即二次触发，冷却后允许第 2 次
  EXPECT_FALSE(rec.canTrigger(14.0));
  EXPECT_TRUE(rec.canTrigger(16.5));
}

TEST(RecoveryManager, TriggersOnPhysicalStallAndRespectsRearObstacleAndReset) {
  RecoveryConfig cfg;
  cfg.stall_timeout = 3.0;
  cfg.max_attempts = 2;
  cfg.cooldown = 1.0;
  cfg.progress_reset_m = 0.40;
  RecoveryManager rec(cfg);

  const Eigen::Vector2d stuck(0.0, 0.0);
  EXPECT_FALSE(rec.updateProgressAndCheckStall(stuck, 0.0, 0.25, 0.0));
  EXPECT_FALSE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.02, 0.0), 0.02, 0.25, 2.5));
  EXPECT_TRUE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.02, 0.0), 0.02, 0.25, 3.1));

  ASSERT_TRUE(rec.startBackup(stuck, 3.1, "物理卡死无进展"));
  double traveled = 0.0;
  EXPECT_EQ(rec.stepBackup(Eigen::Vector2d(-0.10, 0.0), 3.8, true, traveled),
            BackupFinishReason::kRearObstacle);
  EXPECT_FALSE(rec.isBackingUp());
  EXPECT_EQ(rec.attempts(), 1);

  // 正常前进超过 0.40m 后，连续尝试次数自动清零
  EXPECT_FALSE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.35, 0.0), 0.0, 0.25, 6.0));
  EXPECT_EQ(rec.attempts(), 0);
}

TEST(RecoveryManager, EnforcesMaxAttemptsAndTimeoutSafety) {
  RecoveryConfig cfg;
  cfg.backup_timeout = 4.0;
  cfg.max_attempts = 1;
  cfg.cooldown = 0.0;
  RecoveryManager rec(cfg);

  ASSERT_TRUE(rec.startBackup(Eigen::Vector2d(0.0, 0.0), 0.0, "卡死"));
  double traveled = 0.0;
  EXPECT_EQ(rec.stepBackup(Eigen::Vector2d(-0.05, 0.0), 4.1, false, traveled),
            BackupFinishReason::kTimeout);
  EXPECT_FALSE(rec.isBackingUp());
  EXPECT_FALSE(rec.canTrigger(10.0));
}

TEST(RecoveryManager, InPlaceHeadWaggingStillTriggersStallRecovery) {
  RecoveryConfig cfg;
  cfg.stall_timeout = 3.0;
  cfg.stall_min_progress_m = 0.06;
  cfg.max_attempts = 2;
  RecoveryManager rec(cfg);

  // 原地左右大幅摆头 (±25°)，但实际位移 < 0.03m，绝不能骗过卡死检测器！
  EXPECT_FALSE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.0, 0.0), 0.0, 0.14, 0.0));
  EXPECT_FALSE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.01, 0.0), 0.45, 0.14, 1.2));
  EXPECT_FALSE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.02, 0.0), -0.45, 0.14, 2.4));
  EXPECT_TRUE(rec.updateProgressAndCheckStall(Eigen::Vector2d(0.01, 0.0), 0.35, 0.14, 3.2));
}
