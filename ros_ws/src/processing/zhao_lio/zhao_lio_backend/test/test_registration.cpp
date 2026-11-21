#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

#include "zhao_lio_backend/backend.h"
#include "zhao_lio_backend/map_io.h"
#include "zhao_lio_backend/registration.h"
#include "zhao_lio_backend/scan_context.h"

using namespace zhao_lio_backend;

namespace {

// Room [-8,8]x[-6,6]x[-1,3] with a box obstacle; dense surface samples.
std::vector<Eigen::Vector3f> room(bool corridor) {
  std::vector<Eigen::Vector3f> v;
  const float X = corridor ? 200.0f : 8.0f, Y = corridor ? 1.5f : 6.0f, s = 0.05f;
  for (float a = -X; a <= X; a += s)
    for (float b = -1; b <= 3; b += s) { v.emplace_back(a, -Y, b); v.emplace_back(a, Y, b); }
  for (float a = -X; a <= X; a += s)
    for (float b = -Y; b <= Y; b += s) { v.emplace_back(a, b, -1); v.emplace_back(a, b, 3); }
  if (!corridor) {
    for (float a = -Y; a <= Y; a += s)
      for (float b = -1; b <= 3; b += s) { v.emplace_back(-X, a, b); v.emplace_back(X, a, b); }
    for (float a = 2; a <= 4; a += s)
      for (float b = -1; b <= 1; b += s) { v.emplace_back(a, 2, b); v.emplace_back(4, a - 2, b); }
  }
  return v;
}

std::vector<Eigen::Vector3f> sample_in_frame(const std::vector<Eigen::Vector3f>& world, const Pose& T_world_src,
                                             int n, std::mt19937& rng) {
  std::uniform_int_distribution<std::size_t> pick(0, world.size() - 1);
  std::normal_distribution<float> noise(0, 0.01f);
  const Pose inv = T_world_src.inverse();
  std::vector<Eigen::Vector3f> out;
  for (int k = 0; k < n; ++k) {
    const Eigen::Vector3f p = world[pick(rng)];
    if ((p.cast<double>() - T_world_src.translation()).norm() > 15) continue;
    out.push_back((inv * p.cast<double>()).cast<float>() + Eigen::Vector3f(noise(rng), noise(rng), noise(rng)));
  }
  return out;
}

}  // namespace

TEST(Registration, RecoversOffset) {
  std::mt19937 rng(7);
  const auto world = room(false);
  RegistrationParams p;
  TargetMap target(p);
  target.build(world);
  const Pose truth = pose_from(rot_z(0.3), {1.0, -0.5, 0.2});
  const auto src = sample_in_frame(world, truth, 4000, rng);
  Pose init = truth * se3_exp((Vec6() << 0.6, -0.5, 0.1, 0.0, 0.0, 0.08).finished());
  const RegistrationResult r = register_scan(target, src, init, p, true);
  EXPECT_TRUE(r.converged);
  EXPECT_LT((r.T.translation() - truth.translation()).norm(), 0.03);
  EXPECT_LT(so3_log(r.T.linear().transpose() * truth.linear()).norm(), 0.01);
  EXPECT_GT(r.inlier_ratio, 0.8);
  EXPECT_EQ(r.rank, 6);
}

TEST(Registration, CorridorDropsAxialDirection) {
  std::mt19937 rng(8);
  const auto world = room(true);
  RegistrationParams p;
  TargetMap target(p);
  target.build(world);
  const Pose truth = pose_from(Eigen::Matrix3d::Identity(), {0.0, 0.2, 0.0});
  const auto src = sample_in_frame(world, truth, 4000, rng);
  const RegistrationResult r = register_scan(target, src, truth, p, false);
  EXPECT_EQ(r.rank, 5);
  // The dropped direction is (almost) pure x translation.
  const Eigen::Matrix<double, 1, 6> ex = (Eigen::Matrix<double, 1, 6>() << 1, 0, 0, 0, 0, 0).finished();
  EXPECT_LT((r.sqrt_info * ex.transpose()).norm(), 1.0);
}

TEST(ScanContext, RecoversYaw) {
  std::mt19937 rng(9);
  const auto world = room(false);
  ScanContextParams p;
  const Pose c = pose_from(Eigen::Matrix3d::Identity(), {0.5, 0.5, 0});
  const double yaw = 1.0;
  const Pose q = pose_from(rot_z(yaw), {0.5, 0.5, 0});
  const ScanContext sc_c = ScanContext::make(sample_in_frame(world, c, 30000, rng), p);
  const ScanContext sc_q = ScanContext::make(sample_in_frame(world, q, 30000, rng), p);
  ScanContextDb db(p);
  db.add(sc_c);
  const ScMatch m = db.query(sc_q, [](int) { return true; });
  ASSERT_EQ(m.index, 0);
  EXPECT_LT(m.distance, 0.2);
  // R_CQ = Rz(yaw): T_map_Q = T_map_C * Rz(m.yaw)
  double err = std::remainder(m.yaw - yaw, 2 * M_PI);
  EXPECT_LT(std::abs(err), 2 * 2 * M_PI / p.sectors);
}

TEST(BackendLocalization, StationaryManualInitialPoseTriggersRelocalization) {
  std::mt19937 rng(42);
  const auto world = room(false);
  const auto tmp_dir = std::filesystem::temp_directory_path() / "zhao_lio_stationary_reloc_test";
  std::filesystem::remove_all(tmp_dir);

  // 1) Save a reference map package with 1 keyframe at origin
  {
    BackendParams mp;
    mp.mode = Mode::kMapping;
    mp.kf_accum_frames = 3;
    Backend mapper(mp);
    const auto scan_origin = sample_in_frame(world, Pose::Identity(), 3000, rng);
    for (int i = 0; i < 3; ++i) {
      mapper.push(1.0 + 0.1 * i, Pose::Identity(), scan_origin, 0);
    }
    std::string err;
    ASSERT_TRUE(mapper.save_map(tmp_dir.string(), &err)) << err;
  }

  // 2) Start localization stationary at an offset where ScanContext alone is disabled (0 candidates)
  BackendParams lp;
  lp.mode = Mode::kLocalization;
  lp.kf_accum_frames = 3;
  lp.reloc_sc_candidates = 0;
  Backend loc(lp);
  std::string err;
  ASSERT_TRUE(loc.load_map(tmp_dir.string(), &err)) << err;

  const Pose truth = pose_from(rot_z(0.25), {1.2, -0.8, 0.0});
  const auto scan_at_truth = sample_in_frame(world, truth, 3000, rng);

  // Push 3 stationary scans -> kf 0 fails because has_initial_pose is false and sc_candidates=0
  BackendOutput out;
  for (int i = 0; i < 3; ++i) {
    out = loc.push(10.0 + 0.1 * i, Pose::Identity(), scan_at_truth, 0);
  }
  ASSERT_EQ(loc.state(), State::kInitializing);
  ASSERT_FALSE(out.trusted);

  // Bogus manual initial pose far outside room must still be rejected by 3D registration
  loc.set_initial_pose(pose_from(Eigen::Matrix3d::Identity(), {25.0, 25.0, 0.0}));
  for (int i = 0; i < 3; ++i) {
    out = loc.push(11.0 + 0.1 * i, Pose::Identity(), scan_at_truth, 0);
  }
  EXPECT_EQ(loc.state(), State::kInitializing);
  EXPECT_FALSE(out.trusted);

  // Operator clicks 2D Pose Estimate (even with ~20 deg & 0.35 m rough error) while STATIONARY
  const Pose rough_guess = truth * se3_exp((Vec6() << 0.25, -0.25, 0.0, 0.0, 0.0, 0.32).finished());
  loc.set_initial_pose(rough_guess);
  for (int i = 0; i < 3; ++i) {
    out = loc.push(12.0 + 0.1 * i, Pose::Identity(), scan_at_truth, 0);
  }
  EXPECT_EQ(loc.state(), State::kNormal);
  EXPECT_TRUE(out.trusted);

  std::filesystem::remove_all(tmp_dir);
}

TEST(BackendLocalization, HighThresholdGlobalRelocRejectsUnmappedRoomAndFloorOnlyAndAcceptsConsistentTruePose) {
  std::mt19937 rng(123);
  const std::string real_map_dir =
      "/home/lsy/cs_project/robot/experiments/zhao_lio_map_preprocessed_mid70_20261116_195353";
  if (!std::filesystem::is_directory(real_map_dir)) {
    GTEST_SKIP() << "Real MID-70 map not present on this machine";
  }

  BackendParams lp;
  lp.mode = Mode::kLocalization;
  lp.kf_accum_frames = 2;
  Backend loc(lp);
  std::vector<std::string> logs;
  loc.set_log_callback([&](const std::string& m) {
    logs.push_back(m);
    std::fprintf(stderr, "[test-log] %s\n", m.c_str());
  });
  std::string err;
  ASSERT_TRUE(loc.load_map(real_map_dir, &err)) << err;

  // Case 1: Robot is actually in an UNMAPPED room [-5, 5] x [-4, 4] with floor z=0 and one small box.
  // Floor z=0 + accidental wall overlap MUST NOT falsely trigger global relocalization!
  std::vector<Eigen::Vector3f> wrong_room;
  for (float x = 0.5f; x <= 6.0f; x += 0.12f) {
    for (float y = -2.2f; y <= 2.2f; y += 0.12f) {
      wrong_room.emplace_back(x, y, 0.0f);  // dense flat floor
    }
  }
  for (float x = 0.5f; x <= 6.0f; x += 0.15f) {
    for (float z = 0.0f; z <= 2.2f; z += 0.15f) {
      wrong_room.emplace_back(x, 1.3f, z);   // one side wall
      wrong_room.emplace_back(x, -1.8f, z);  // opposite wall at wrong width
    }
  }
  for (float y = -1.8f; y <= 1.3f; y += 0.15f) {
    for (float z = 0.0f; z <= 2.2f; z += 0.15f) {
      wrong_room.emplace_back(4.7f, y, z);   // end wall not matching map
    }
  }

  BackendOutput out;
  for (int step = 0; step < 6; ++step) {
    out = loc.push(1.0 + 1.2 * step, Pose::Identity(), wrong_room, 0);
  }
  EXPECT_NE(loc.state(), State::kNormal) << "Unmapped room falsely passed global relocalization!";
  EXPECT_FALSE(out.trusted);

  // Case 2: Load two consecutive real keyframes (kf 0 & kf 1) from the real MID-70 map package:
  // Global relocalization requires 2 consistent keyframes: 1st keyframe stays INITIALIZING, 2nd locks NORMAL!
  std::ifstream kf_in(std::filesystem::path(real_map_dir) / "keyframes.txt");
  std::ifstream bin_in(std::filesystem::path(real_map_dir) / "clouds.bin", std::ios::binary);
  ASSERT_TRUE(kf_in && bin_in);
  struct KfData {
    Pose T_map;
    std::vector<Eigen::Vector3f> cloud;
  };
  std::vector<KfData> real_kfs;
  std::string line;
  while (std::getline(kf_in, line) && real_kfs.size() < 4) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    int id, sess;
    double t, x, y, z, qx, qy, qz, qw;
    std::size_t n;
    if (!(ss >> id >> t >> sess >> x >> y >> z >> qx >> qy >> qz >> qw >> n)) continue;
    uint32_t stored = 0;
    bin_in.read(reinterpret_cast<char*>(&stored), sizeof(stored));
    KfData d;
    d.T_map = pose_from(Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix(), {x, y, z});
    d.cloud.resize(stored);
    bin_in.read(reinterpret_cast<char*>(d.cloud.data()), static_cast<std::streamsize>(stored * 3 * sizeof(float)));
    real_kfs.push_back(std::move(d));
  }
  ASSERT_GE(real_kfs.size(), 2u);

  Backend loc_real(lp);
  loc_real.set_log_callback([&](const std::string& m) {
    logs.push_back(m);
    std::fprintf(stderr, "[real-log] %s\n", m.c_str());
  });
  ASSERT_TRUE(loc_real.load_map(real_map_dir, &err));

  // Start odom with an unknown arbitrary offset from map!
  const Pose T_map_odom_true = pose_from(rot_z(1.1), {3.5, -2.0, 0.0});
  const Pose T_odom_0 = T_map_odom_true.inverse() * real_kfs[0].T_map;
  const Pose T_odom_1 = T_map_odom_true.inverse() * real_kfs[1].T_map;

  auto to_odom = [](const std::vector<Eigen::Vector3f>& body_pts, const Pose& T_odom_body) {
    std::vector<Eigen::Vector3f> res;
    res.reserve(body_pts.size());
    for (const auto& p : body_pts) {
      res.push_back((T_odom_body * p.cast<double>()).cast<float>());
    }
    return res;
  };

  // First keyframe alone must NOT prematurely unlock global localization (1/2 candidate only)
  out = loc_real.push(10.0, T_odom_0, to_odom(real_kfs[0].cloud, T_odom_0), 0);
  out = loc_real.push(10.1, T_odom_0, to_odom(real_kfs[0].cloud, T_odom_0), 0);
  EXPECT_EQ(loc_real.state(), State::kInitializing);
  EXPECT_FALSE(out.trusted);

  // Second consistent keyframe (t + 2.2s) confirms global relocalization -> NORMAL trusted!
  out = loc_real.push(12.2, T_odom_1, to_odom(real_kfs[1].cloud, T_odom_1), 0);
  out = loc_real.push(12.3, T_odom_1, to_odom(real_kfs[1].cloud, T_odom_1), 0);
  EXPECT_EQ(loc_real.state(), State::kNormal);
  EXPECT_TRUE(out.trusted);
  EXPECT_LT((out.T_map_body.translation() - real_kfs[1].T_map.translation()).norm(), 0.15);

  // Verify Chinese relocalization logs are emitted
  bool has_chinese = false;
  for (const auto& m : logs) {
    if (m.find("重定位") != std::string::npos) has_chinese = true;
  }
  EXPECT_TRUE(has_chinese);
}

TEST(BackendLocalization, PartialLayoutChangeRelocalizesAndUpdatesLocalPcdAndPgmWhenGood) {
  std::mt19937 rng(2026);
  const auto tmp_dir = std::filesystem::temp_directory_path() / "zhao_lio_local_map_update_test";
  std::filesystem::remove_all(tmp_dir);

  // Build old room [-6,6]x[-5,5]x[0,2.5] + an OLD box at x in [-1.6,-1.0], y in [-1.8,-1.2], z in [0.0,1.0]
  auto make_scene = [](bool with_old_box, bool with_new_cabinet) {
    std::vector<Eigen::Vector3f> v;
    const float X = 6.0f, Y = 5.0f, s = 0.08f;
    for (float a = -X; a <= X; a += s) {
      for (float z = 0.0f; z <= 2.4f; z += s) {
        v.emplace_back(a, -Y, z);
        v.emplace_back(a, Y, z);
      }
      for (float b = -Y; b <= Y; b += 0.12f) {
        v.emplace_back(a, b, 0.0f);
      }
    }
    for (float b = -Y; b <= Y; b += s) {
      for (float z = 0.0f; z <= 2.4f; z += s) {
        v.emplace_back(-X, b, z);
        v.emplace_back(X, b, z);
      }
    }
    if (with_old_box) {
      for (float x = -1.6f; x <= -1.0f; x += 0.05f) {
        for (float y = -1.8f; y <= -1.2f; y += 0.05f) {
          for (float z = 0.05f; z <= 1.0f; z += 0.05f) {
            v.emplace_back(x, y, z);
          }
        }
      }
    }
    if (with_new_cabinet) {
      // Large new cabinet occupying ~30% of local rays: x in [1.4, 2.4], y in [-1.6, 0.4], z in [0.05, 1.25]
      for (float x = 1.4f; x <= 2.4f; x += 0.04f) {
        for (float y = -1.6f; y <= 0.4f; y += 0.04f) {
          for (float z = 0.05f; z <= 1.25f; z += 0.05f) {
            v.emplace_back(x, y, z);
          }
        }
      }
    }
    return v;
  };

  const auto old_world = make_scene(true, false);
  const auto changed_world = make_scene(false, true);

  // 1) Save prior 3D map package + initial 2D map.yaml / map.pgm (marking old box as occupied=0)
  {
    BackendParams mp;
    mp.mode = Mode::kMapping;
    mp.kf_accum_frames = 2;
    Backend mapper(mp);
    const auto scan0 = sample_in_frame(old_world, Pose::Identity(), 5000, rng);
    mapper.push(1.0, Pose::Identity(), scan0, 0);
    mapper.push(1.1, Pose::Identity(), scan0, 0);
    std::string err;
    ASSERT_TRUE(mapper.save_map(tmp_dir.string(), &err)) << err;

    // Write initial 2D PGM [-7, 7] x [-6, 6] at 0.05 m resolution (280 x 240)
    const int W = 280, H = 240;
    const double ox = -7.0, oy = -6.0, res = 0.05;
    std::vector<uint8_t> img(W * H, 205);  // unknown
    for (const auto& p : old_world) {
      if (p.z() < 0.18f || p.z() > 1.40f) continue;
      const int col = static_cast<int>(std::floor((p.x() - ox) / res));
      const int row = static_cast<int>(std::floor((p.y() - oy) / res));
      if (col >= 0 && col < W && row >= 0 && row < H) {
        img[(H - 1 - row) * W + col] = 0;  // P5 flipped row: 0 = occupied
      }
    }
    {
      std::ofstream pgm(tmp_dir / "map.pgm", std::ios::binary);
      pgm << "P5\n" << W << " " << H << "\n255\n";
      pgm.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
    }
    {
      std::ofstream yml(tmp_dir / "map.yaml");
      yml << "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-7.0, -6.0, 0.0]\n"
             "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    }
  }

  // 2) Start localization in the CHANGED room, and give a mismatched Home seed (e.g. robot stopped away from Home):
  //    Must fall through from mismatched Home seed -> ScanContext global reloc, pass despite ~30% layout change,
  //    then locally update map.pcd & map.pgm ONLY after localization is NORMAL & good!
  {
    BackendParams lp;
    lp.mode = Mode::kLocalization;
    lp.kf_accum_frames = 2;
    lp.kf_dist = 0.35;
    lp.map_update_save_interval = 0.0;  // flush immediately in test
    Backend loc(lp);
    std::string err;
    ASSERT_TRUE(loc.load_map(tmp_dir.string(), &err)) << err;

    // Seed a wrong Home point (e.g. (5.5, 4.5)) while robot is actually near (0.0, 0.0)
    loc.set_initial_pose(pose_from(Eigen::Matrix3d::Identity(), {5.5, 4.5, 0.0}));

    const Pose p0 = Pose::Identity();
    const auto scan0 = sample_in_frame(changed_world, p0, 5000, rng);
    // First keyframe: Home seed fails, falls through to global reloc 1/2 -> still INITIALIZING, no map edit yet!
    loc.push(10.0, p0, scan0, 0);
    BackendOutput out = loc.push(10.1, p0, scan0, 0);
    EXPECT_EQ(loc.state(), State::kInitializing);
    EXPECT_FALSE(out.trusted);

    // Second keyframe (stationary 1.2s later): confirms 2/2 -> NORMAL trusted!
    loc.push(11.4, p0, scan0, 0);
    out = loc.push(11.5, p0, scan0, 0);
    ASSERT_EQ(loc.state(), State::kNormal);
    ASSERT_TRUE(out.trusted);

    // Push 3 good keyframes moving slightly so zhao_lio local updates accumulate:
    // On keyframe A ONLY, add a transient pedestrian at (0.0, 2.0, 0.6) -> must NOT enter map.pcd / map.pgm!
    auto to_odom = [](const std::vector<Eigen::Vector3f>& body_pts, const Pose& T_odom_body) {
      std::vector<Eigen::Vector3f> res;
      res.reserve(body_pts.size());
      for (const auto& p : body_pts) res.push_back((T_odom_body * p.cast<double>()).cast<float>());
      return res;
    };

    const Pose p1 = pose_from(rot_z(0.05), {0.40, 0.0, 0.0});
    auto scan1_body = sample_in_frame(changed_world, p1, 6000, rng);
    for (float z = 0.2f; z <= 1.2f; z += 0.05f) {
      scan1_body.push_back((p1.inverse() * Eigen::Vector3d(0.0, 2.0, z)).cast<float>());  // 1-frame pedestrian
    }
    loc.push(12.0, p1, to_odom(scan1_body, p1), 0);
    out = loc.push(12.1, p1, to_odom(scan1_body, p1), 0);
    ASSERT_EQ(loc.state(), State::kNormal);

    // Keyframe B & C: no pedestrian; dense rays through (-1.3, -1.5) to wall y=-5.0, and hitting new cabinet (1.8, -0.6)
    for (int step = 0; step < 2; ++step) {
      const Pose pk = pose_from(rot_z(-0.05 * (step + 1)), {0.40 * (step + 2), -0.15 * (step + 1), 0.0});
      auto scan_body = sample_in_frame(changed_world, pk, 6000, rng);
      // Ensure dense horizontal wall hits behind the removed old box (-1.3, -1.5)
      for (float x = -2.2f; x <= -0.6f; x += 0.04f) {
        for (float z = 0.45f; z <= 1.15f; z += 0.10f) {
          scan_body.push_back((pk.inverse() * Eigen::Vector3d(x, -5.0, z)).cast<float>());
        }
      }
      loc.push(13.0 + step, pk, to_odom(scan_body, pk), 0);
      out = loc.push(13.1 + step, pk, to_odom(scan_body, pk), 0);
      ASSERT_EQ(loc.state(), State::kNormal);
    }
  }  // ~Backend flushes any pending updates

  // 3) Verify updated map.pcd on disk
  std::vector<Eigen::Vector3f> updated_pcd;
  std::string err;
  ASSERT_TRUE(read_pcd((tmp_dir / "map.pcd").string(), updated_pcd, &err)) << err;
  int new_cabinet_pts = 0, pedestrian_pts = 0, old_box_pts = 0;
  for (const auto& p : updated_pcd) {
    if (p.x() >= 1.45f && p.x() <= 2.35f && p.y() >= -1.55f && p.y() <= 0.35f && p.z() >= 0.20f) ++new_cabinet_pts;
    if (std::hypot(p.x() - 0.0f, p.y() - 2.0f) < 0.25f && p.z() >= 0.20f) ++pedestrian_pts;
    if (p.x() >= -1.55f && p.x() <= -1.05f && p.y() >= -1.75f && p.y() <= -1.25f && p.z() >= 0.25f && p.z() <= 1.0f)
      ++old_box_pts;
  }
  EXPECT_GT(new_cabinet_pts, 20) << "Confirmed new cabinet from zhao_lio clouds should be added to map.pcd";
  EXPECT_EQ(pedestrian_pts, 0) << "1-keyframe transient pedestrian must NOT pollute map.pcd";
  EXPECT_EQ(old_box_pts, 0) << "Removed old box traversed by horizontal rays should be cleared from map.pcd";

  // 4) Verify updated map.pgm on disk
  std::ifstream pgm_in(tmp_dir / "map.pgm", std::ios::binary);
  ASSERT_TRUE(pgm_in);
  std::string magic;
  int W = 0, H = 0, maxv = 0;
  pgm_in >> magic >> W >> H >> maxv;
  pgm_in.get();
  std::vector<uint8_t> pixels(W * H);
  pgm_in.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
  auto pixel_at = [&](double wx, double wy) -> uint8_t {
    const int col = static_cast<int>(std::floor((wx - (-7.0)) / 0.05));
    const int row = static_cast<int>(std::floor((wy - (-6.0)) / 0.05));
    return pixels[(H - 1 - row) * W + col];
  };
  EXPECT_EQ(pixel_at(1.80, -0.60), 0) << "New cabinet cell in map.pgm must be occupied (0)";
  EXPECT_NE(pixel_at(0.00, 2.00), 0) << "Transient pedestrian cell in map.pgm must NOT be occupied";
  EXPECT_EQ(pixel_at(-1.30, -1.50), 254) << "Removed old box cell in map.pgm must be cleared to free (254)";

  std::filesystem::remove_all(tmp_dir);
}


