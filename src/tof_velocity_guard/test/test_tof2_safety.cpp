#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/LaserScan.h>
#include <tof_velocity_guard/directional_limits.h>
#include <tof_velocity_guard/tof2_protocol.h>

using namespace tof_velocity_guard;

namespace {

Tof2Frame makeClearFrame(std::uint8_t res = 4u, std::uint8_t mask = 0x0Fu) {
  Tof2Frame f;
  f.resolution = res;
  f.sensor_mask = mask;
  f.flags = kTof2FlagPreFiltered | kTof2FlagHasFallback;
  f.seq = 42u;
  f.t_ms = 12345u;
  f.fallback_mm = {{kTof2ZoneClear, kTof2ZoneClear, kTof2ZoneClear, kTof2ZoneClear}};
  const std::size_t n = static_cast<std::size_t>(res) * res;
  for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
    for (std::size_t z = 0; z < n; ++z) {
      f.zones_mm[ch][z] = (mask & (1u << ch)) ? kTof2ZoneClear : kTof2ZoneInvalid;
    }
    if ((mask & (1u << ch)) == 0u) {
      f.fallback_mm[ch] = kTof2ZoneInvalid;
    }
  }
  return f;
}

}  // namespace

TEST(Tof2ProtocolTest, EncodeDecodeWithNoiseAndSplitChunks) {
  Tof2Frame tx = makeClearFrame(4u, 0x0Fu);
  tx.seq = 777u;
  tx.t_ms = 987654u;
  tx.fallback_mm = {{1200u, 3500u, 850u, kTof2ZoneClear}};
  tx.zones_mm[0][5] = 1234u;
  tx.zones_mm[2][10] = 860u;

  const auto bytes = encodeTof2Frame(tx);
  ASSERT_EQ(bytes.size(), 152u);

  // Prefix with junk bytes including a false 0xAA 0x55 header + corrupted copy
  std::vector<std::uint8_t> stream = {0x11, 0xAA, 0x55, 0x99, 0x00, 0xAA};
  auto corrupted = bytes;
  corrupted[30] ^= 0xFFu;
  stream.insert(stream.end(), corrupted.begin(), corrupted.end());
  stream.insert(stream.end(), bytes.begin(), bytes.end());

  Tof2StreamParser parser;
  std::vector<Tof2Frame> out;
  // Feed in odd-sized chunks to test streaming reassembly
  for (std::size_t i = 0; i < stream.size(); i += 7u) {
    const std::size_t n = std::min<std::size_t>(7u, stream.size() - i);
    parser.feedBytes(&stream[i], n, out);
  }
  ASSERT_EQ(out.size(), 1u);
  EXPECT_GE(parser.crcErrors(), 1u);
  EXPECT_EQ(out[0].resolution, 4u);
  EXPECT_EQ(out[0].seq, 777u);
  EXPECT_EQ(out[0].t_ms, 987654u);
  EXPECT_EQ(out[0].fallback_mm[0], 1200u);
  EXPECT_EQ(out[0].zones_mm[0][5], 1234u);
  EXPECT_EQ(out[0].zones_mm[2][10], 860u);
}

TEST(Tof2ProtocolTest, EncodeDecode8x8FrameSize) {
  Tof2Frame tx = makeClearFrame(8u, 0x0Fu);
  tx.zones_mm[3][63] = 2345u;
  const auto bytes = encodeTof2Frame(tx);
  ASSERT_EQ(bytes.size(), 536u);

  Tof2StreamParser parser;
  std::vector<Tof2Frame> out;
  parser.feedBytes(bytes.data(), bytes.size(), out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].resolution, 8u);
  EXPECT_EQ(out[0].zones_mm[3][63], 2345u);
}

TEST(Tof2SafetyFilterTest, PitchDown15DegRejectsFloorAndDetectsWall) {
  Tof2FilterConfig cfg;
  cfg.max_range = 3.5;
  cfg.z_min_body = -0.35;
  cfg.z_max_body = 0.35;
  cfg.min_consistent_zones = 2;
  Tof2SafetyFilter filter(cfg);

  // Drone at h = 0.80 m pitched nose-down +15 deg (+0.2618 rad in REP-103)
  const double pitch = 15.0 * 3.141592653589793 / 180.0;
  Tof2Frame f = makeClearFrame(4u, 0x0Fu);

  // Row 3 (bottom, -23.4 deg body -> -38.4 deg world) hits floor at h=0.80m => d = 1.29 m
  // Row 2 (-8.2 deg body -> -23.2 deg world) hits floor at h=0.80m => d = 2.03 m
  for (int c = 0; c < 4; ++c) {
    f.zones_mm[0][3 * 4 + c] = 1290u;
    f.zones_mm[0][2 * 4 + c] = 2030u;
  }

  // Case A: Corridor ahead is empty (rows 0, 1 are clear): floor hits MUST NOT cause false braking!
  const auto out_clear = filter.process(f, true, 0.0, pitch, true);
  EXPECT_NEAR(out_clear.cardinal_ranges[0], 3.5f, 1e-3f);
  EXPECT_NEAR(out_clear.sector_ranges[0], 3.5f, 1e-3f);

  // Case B: Vertical wall at 2.2 m ahead hits rows 0 and 1
  for (int c = 1; c <= 2; ++c) {
    f.zones_mm[0][0 * 4 + c] = 2250u;
    f.zones_mm[0][1 * 4 + c] = 2210u;
  }
  const auto out_wall = filter.process(f, true, 0.0, pitch, false);
  EXPECT_GT(out_wall.cardinal_ranges[0], 2.0f);
  EXPECT_LT(out_wall.cardinal_ranges[0], 2.3f);
}

TEST(Tof2SafetyFilterTest, SingleCellGlitchRejectedWhileTwoCellObstacleDetected) {
  Tof2FilterConfig cfg;
  cfg.min_consistent_zones = 2;
  cfg.cluster_tolerance_m = 0.20;
  Tof2SafetyFilter filter(cfg);

  Tof2Frame f = makeClearFrame(4u, 0x0Fu);
  // Put a single isolated flying-pixel glitch at 0.40 m on front sensor
  f.zones_mm[0][1 * 4 + 1] = 400u;
  const auto out_glitch = filter.process(f, true, 0.0, 0.0, false);
  EXPECT_NEAR(out_glitch.cardinal_ranges[0], 3.5f, 1e-3f);

  // Add a real 2-zone thin pole at 1.40 m (2 vertical rows in same column) alongside the 0.40 m glitch
  f.zones_mm[0][1 * 4 + 2] = 1400u;
  f.zones_mm[0][2 * 4 + 2] = 1420u;
  const auto out_pole = filter.process(f, true, 0.0, 0.0, false);
  // Must ignore the isolated 0.40 m outlier and lock onto the confirmed 1.40 m pole!
  EXPECT_GT(out_pole.cardinal_ranges[0], 1.25f);
  EXPECT_LT(out_pole.cardinal_ranges[0], 1.45f);
}

TEST(Tof2SafetyFilterTest, ImuUnavailableFallsBackToStm32MiddleRowAndOfflineTriggersNan) {
  Tof2SafetyFilter filter;
  // Front online (fallback 0.90m), Rear OFFLINE (mask bit 1 = 0), Left online clear, Right online 1.50m
  Tof2Frame f = makeClearFrame(4u, 0x0Du);  // binary 1101 -> rear offline
  f.fallback_mm = {{900u, 0u, kTof2ZoneClear, 1500u}};

  const auto out = filter.process(f, /*has_attitude=*/false, 0.0, 0.0, false);
  EXPECT_FALSE(out.used_attitude);
  EXPECT_NEAR(out.cardinal_ranges[0], 0.90f, 1e-3f);
  EXPECT_TRUE(std::isnan(out.cardinal_ranges[1]));  // Rear offline -> NaN -> 0 m/s fail-safe stop!
  EXPECT_NEAR(out.cardinal_ranges[2], 3.50f, 1e-3f);
  EXPECT_NEAR(out.cardinal_ranges[3], 1.50f, 1e-3f);
  // Diagonal sectors touching offline Rear (BL=3, BR=5) must also be NaN!
  EXPECT_TRUE(std::isnan(out.sector_ranges[3]));
  EXPECT_TRUE(std::isnan(out.sector_ranges[5]));
  // Front-Left diagonal (FL=1) conservatively takes min(0.90, 3.50) = 0.90 m
  EXPECT_NEAR(out.sector_ranges[1], 0.90f, 1e-3f);
}

TEST(Tof2SafetyFilterTest, Diagonal45DegCornerDetectedAndHalfSpaceBlocksApproach) {
  Tof2SafetyFilter filter;
  Tof2Frame f = makeClearFrame(4u, 0x0Fu);
  // Obstacle in front-left corner hits Front sensor leftmost col (c=0, +23.4 deg) on rows 1 & 2 at 0.70 m
  f.zones_mm[0][1 * 4 + 0] = 700u;
  f.zones_mm[0][2 * 4 + 0] = 720u;

  const auto out = filter.process(f, true, 0.0, 0.0, false);
  // Sector 1 (FL, +45 deg) must catch this corner (~0.70 m) while straight-ahead Sector 0 (F) stays clear!
  EXPECT_NEAR(out.sector_ranges[0], 3.50f, 1e-3f);
  EXPECT_LT(out.sector_ranges[1], 0.75f);
  EXPECT_GT(out.sector_ranges[1], 0.60f);

  // Build LaserScan and verify half-space projection blocks diagonal FL velocity (1.0, 1.0)
  sensor_msgs::LaserScan::Ptr scan(new sensor_msgs::LaserScan());
  const ros::Time now(100.0);
  scan->header.stamp = now;
  scan->angle_min = 0.0f;
  scan->angle_increment = 0.7853981633974483f;
  scan->range_min = 0.03f;
  scan->range_max = 3.50f;
  scan->ranges.assign(out.sector_ranges.begin(), out.sector_ranges.end());

  const auto constraints = buildSectorConstraints(scan, now, 0.2, 0.35, 0.30, 0.30, 2.0);
  ASSERT_EQ(constraints.size(), 8u);

  double vx = 1.0, vy = 1.0;  // 1.414 m/s directly into the FL corner!
  projectVelocityHalfSpaces(vx, vy, constraints);
  const double v_fl = (vx + vy) / std::sqrt(2.0);
  EXPECT_LE(v_fl, constraints[1].max_speed + 1e-6);
  EXPECT_LT(v_fl, 0.45);

  // Retreating away from the FL corner within clear-sector braking speed (-0.8, -0.8 -> 1.13 m/s < 1.29 m/s)
  // must remain completely unrestricted, while (-1.0, -1.0 -> 1.414 m/s) is capped to clear-sector braking speed!
  double rx = -0.8, ry = -0.8;
  projectVelocityHalfSpaces(rx, ry, constraints);
  EXPECT_NEAR(rx, -0.8, 1e-6);
  EXPECT_NEAR(ry, -0.8, 1e-6);

  double fx = -1.0, fy = -1.0;
  projectVelocityHalfSpaces(fx, fy, constraints);
  EXPECT_NEAR(std::hypot(fx, fy), constraints[5].max_speed, 1e-5);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
