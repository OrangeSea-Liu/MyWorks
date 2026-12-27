#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace tof_velocity_guard {

constexpr std::uint8_t kTof2Sync0 = 0xAAu;
constexpr std::uint8_t kTof2Sync1 = 0x55u;
constexpr std::uint8_t kTof2Version = 0x02u;
constexpr std::size_t kTof2Channels = 4u;
constexpr std::size_t kTof2HeaderBytes = 14u;
constexpr std::size_t kTof2FallbackBytes = 8u;
constexpr std::size_t kTof2CrcBytes = 2u;
constexpr std::size_t kTof2MaxZones = 64u;
constexpr std::size_t kTof2MaxFrameBytes =
    kTof2HeaderBytes + kTof2FallbackBytes + kTof2Channels * kTof2MaxZones * 2u + kTof2CrcBytes;

constexpr std::uint8_t kTof2FlagPreFiltered = 0x01u;
constexpr std::uint8_t kTof2FlagHasFallback = 0x02u;

constexpr std::uint16_t kTof2ZoneInvalid = 0x0000u;
constexpr std::uint16_t kTof2ZoneClear = 0xFFFFu;

constexpr std::size_t kSectorCount = 8u;  // 0:F, 1:FL, 2:L, 3:BL, 4:B, 5:BR, 6:R, 7:FR

inline std::uint16_t tofCrc16(const std::uint8_t* data, std::size_t length) {
  std::uint16_t crc = 0xFFFFu;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
  }
  return crc;
}

inline std::uint16_t readLe16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
}

inline std::uint32_t readLe32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) |
         (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) |
         (static_cast<std::uint32_t>(p[3]) << 24);
}

inline void writeLe16(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
}

inline void writeLe32(std::uint8_t* p, std::uint32_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
  p[3] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
}

inline std::size_t tof2FrameSize(std::uint8_t resolution) {
  if (resolution != 4u && resolution != 8u) {
    return 0u;
  }
  const std::size_t zones = static_cast<std::size_t>(resolution) * resolution;
  return kTof2HeaderBytes + kTof2FallbackBytes + kTof2Channels * zones * 2u + kTof2CrcBytes;
}

struct Tof2Frame {
  std::uint8_t resolution = 4u;
  std::uint8_t sensor_mask = 0u;
  std::uint8_t flags = 0u;
  std::uint32_t seq = 0u;
  std::uint32_t t_ms = 0u;
  std::array<std::uint16_t, kTof2Channels> fallback_mm{{0u, 0u, 0u, 0u}};
  std::array<std::array<std::uint16_t, kTof2MaxZones>, kTof2Channels> zones_mm{};
};

inline std::vector<std::uint8_t> encodeTof2Frame(const Tof2Frame& frame) {
  const std::size_t total = tof2FrameSize(frame.resolution);
  if (total == 0u) {
    return {};
  }
  const std::size_t zones = static_cast<std::size_t>(frame.resolution) * frame.resolution;
  std::vector<std::uint8_t> out(total, 0u);
  out[0] = kTof2Sync0;
  out[1] = kTof2Sync1;
  out[2] = kTof2Version;
  out[3] = frame.resolution;
  out[4] = frame.sensor_mask;
  out[5] = frame.flags;
  writeLe32(&out[6], frame.seq);
  writeLe32(&out[10], frame.t_ms);
  for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
    writeLe16(&out[14u + 2u * ch], frame.fallback_mm[ch]);
  }
  std::size_t offset = kTof2HeaderBytes + kTof2FallbackBytes;
  for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
    for (std::size_t z = 0; z < zones; ++z) {
      writeLe16(&out[offset], frame.zones_mm[ch][z]);
      offset += 2u;
    }
  }
  const std::uint16_t crc = tofCrc16(out.data(), total - kTof2CrcBytes);
  writeLe16(&out[total - kTof2CrcBytes], crc);
  return out;
}

class Tof2StreamParser {
 public:
  Tof2StreamParser() { buf_.reserve(kTof2MaxFrameBytes * 2u); }

  void reset() { buf_.clear(); }

  std::size_t crcErrors() const { return crc_errors_; }

  bool feedByte(std::uint8_t byte, Tof2Frame& out_frame) {
    buf_.push_back(byte);
    return tryParse(out_frame);
  }

  void feedBytes(const std::uint8_t* data, std::size_t count, std::vector<Tof2Frame>& frames) {
    for (std::size_t i = 0; i < count; ++i) {
      Tof2Frame frame;
      if (feedByte(data[i], frame)) {
        frames.push_back(frame);
      }
    }
  }

 private:
  bool tryParse(Tof2Frame& out) {
    while (buf_.size() >= 2u) {
      if (buf_[0] != kTof2Sync0 || buf_[1] != kTof2Sync1) {
        buf_.erase(buf_.begin());
        continue;
      }
      if (buf_.size() < 4u) {
        return false;
      }
      const std::uint8_t ver = buf_[2];
      const std::uint8_t res = buf_[3];
      const std::size_t frame_len = tof2FrameSize(res);
      if (ver != kTof2Version || frame_len == 0u) {
        buf_.erase(buf_.begin());
        continue;
      }
      if (buf_.size() < frame_len) {
        return false;
      }
      const std::uint16_t expected_crc = readLe16(&buf_[frame_len - kTof2CrcBytes]);
      const std::uint16_t actual_crc = tofCrc16(buf_.data(), frame_len - kTof2CrcBytes);
      if (expected_crc != actual_crc) {
        ++crc_errors_;
        buf_.erase(buf_.begin());
        continue;
      }

      out.resolution = res;
      out.sensor_mask = buf_[4];
      out.flags = buf_[5];
      out.seq = readLe32(&buf_[6]);
      out.t_ms = readLe32(&buf_[10]);
      for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
        out.fallback_mm[ch] = readLe16(&buf_[14u + 2u * ch]);
      }
      const std::size_t zones = static_cast<std::size_t>(res) * res;
      std::size_t offset = kTof2HeaderBytes + kTof2FallbackBytes;
      for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
        for (std::size_t z = 0; z < zones; ++z) {
          out.zones_mm[ch][z] = readLe16(&buf_[offset]);
          offset += 2u;
        }
        for (std::size_t z = zones; z < kTof2MaxZones; ++z) {
          out.zones_mm[ch][z] = kTof2ZoneInvalid;
        }
      }
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(frame_len));
      return true;
    }
    return false;
  }

  std::vector<std::uint8_t> buf_;
  std::size_t crc_errors_ = 0u;
};

struct Tof2Point3D {
  float x;
  float y;
  float z;
  std::uint8_t channel;
  bool in_safety_band;
};

struct Tof2FilterConfig {
  double min_range = 0.03;
  double max_range = 3.50;
  double fov_rad = 1.0471975512;         // 60 deg square FoV of VL53L7CX
  double z_min_body = -0.35;             // Lower bound of rotor safety height band (m)
  double z_max_body = 0.35;              // Upper bound of rotor safety height band (m)
  double beam_band_scale = 0.65;         // Account for finite per-zone angular beam height at long range
  int min_consistent_zones = 2;          // Require >=2 consistent zones to reject 1-cell flying glitch
  double cluster_tolerance_m = 0.20;     // Distance agreement threshold for a confirmed pair (m)
  bool flip_vertical = false;            // Flip row index if sensors are mounted upside-down
  bool flip_horizontal = false;          // Flip col index if optical axis is mirrored
  bool use_fallback_without_imu = true;  // Use STM32 middle-row fallback when IMU attitude is unavailable
};

struct Tof2SafetyOutput {
  std::array<float, kTof2Channels> cardinal_ranges{};   // [front, rear, left, right] (m), NaN=offline
  std::array<float, kSectorCount> sector_ranges{};      // 8 sectors (0..315 deg step 45 deg), NaN=offline
  bool used_attitude = false;
  std::vector<Tof2Point3D> points_level;                // Optional leveled 3D points for debug cloud
};

inline void quaternionToRollPitch(double qx, double qy, double qz, double qw,
                                  double& roll, double& pitch) {
  const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (norm < 1e-9) {
    roll = 0.0;
    pitch = 0.0;
    return;
  }
  qx /= norm;
  qy /= norm;
  qz /= norm;
  qw /= norm;

  const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (qw * qy - qz * qx);
  if (std::abs(sinp) >= 1.0) {
    pitch = std::copysign(1.5707963267948966, sinp);
  } else {
    pitch = std::asin(sinp);
  }
}

class Tof2SafetyFilter {
 public:
  explicit Tof2SafetyFilter(const Tof2FilterConfig& cfg = Tof2FilterConfig()) : cfg_(cfg) {}

  const Tof2FilterConfig& config() const { return cfg_; }

  Tof2SafetyOutput process(const Tof2Frame& frame, bool has_attitude, double roll, double pitch,
                           bool collect_points = false) const {
    Tof2SafetyOutput out;
    out.used_attitude = has_attitude;
    const float nan_f = std::numeric_limits<float>::quiet_NaN();
    const float max_f = static_cast<float>(cfg_.max_range);
    out.cardinal_ranges.fill(nan_f);
    out.sector_ranges.fill(nan_f);

    if (frame.resolution != 4u && frame.resolution != 8u) {
      return out;
    }

    const std::array<bool, kTof2Channels> ch_online{{
        (frame.sensor_mask & 0x01u) != 0u,
        (frame.sensor_mask & 0x02u) != 0u,
        (frame.sensor_mask & 0x04u) != 0u,
        (frame.sensor_mask & 0x08u) != 0u,
    }};

    // Fast fail-safe path: if IMU attitude is unavailable and STM32 provided precomputed middle-row fallbacks,
    // use fallback_mm[4] for cardinal axes and conservatively derive diagonals from adjacent cardinals.
    if (!has_attitude && cfg_.use_fallback_without_imu &&
        (frame.flags & kTof2FlagHasFallback) != 0u) {
      for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
        if (!ch_online[ch]) {
          out.cardinal_ranges[ch] = nan_f;
          continue;
        }
        const std::uint16_t fb = frame.fallback_mm[ch];
        if (fb == kTof2ZoneClear) {
          out.cardinal_ranges[ch] = max_f;
        } else if (fb == kTof2ZoneInvalid) {
          out.cardinal_ranges[ch] = nan_f;
        } else {
          const double d = static_cast<double>(fb) * 0.001;
          out.cardinal_ranges[ch] = static_cast<float>(std::min(d, cfg_.max_range));
        }
      }
      // Map cardinal ranges onto 8 sectors (diagonals take conservative min of adjacent pair)
      out.sector_ranges[0] = out.cardinal_ranges[0];  // F
      out.sector_ranges[2] = out.cardinal_ranges[2];  // L
      out.sector_ranges[4] = out.cardinal_ranges[1];  // B (rear)
      out.sector_ranges[6] = out.cardinal_ranges[3];  // R
      auto diagMin = [nan_f](float a, float b) {
        if (!std::isfinite(a) || !std::isfinite(b)) return nan_f;
        return std::min(a, b);
      };
      out.sector_ranges[1] = diagMin(out.cardinal_ranges[0], out.cardinal_ranges[2]);  // FL
      out.sector_ranges[3] = diagMin(out.cardinal_ranges[1], out.cardinal_ranges[2]);  // BL
      out.sector_ranges[5] = diagMin(out.cardinal_ranges[1], out.cardinal_ranges[3]);  // BR
      out.sector_ranges[7] = diagMin(out.cardinal_ranges[0], out.cardinal_ranges[3]);  // FR
      return out;
    }

    // Build R = Ry(pitch) * Rx(roll) to level body-frame points into horizontal heading frame
    const double cr = has_attitude ? std::cos(roll) : 1.0;
    const double sr = has_attitude ? std::sin(roll) : 0.0;
    const double cp = has_attitude ? std::cos(pitch) : 1.0;
    const double sp = has_attitude ? std::sin(pitch) : 0.0;

    // Sensor mounting yaw in base_link (+X front, +Y left, +Z up)
    // ch 0=front(0), 1=rear(pi), 2=left(+pi/2), 3=right(-pi/2)
    static constexpr std::array<double, kTof2Channels> kCosYaw{{1.0, -1.0, 0.0, 0.0}};
    static constexpr std::array<double, kTof2Channels> kSinYaw{{0.0, 0.0, 1.0, -1.0}};

    const int res = static_cast<int>(frame.resolution);
    const double half_tan = std::tan(0.5 * cfg_.fov_rad);
    const double half_span = 0.5 * static_cast<double>(res);

    std::array<std::vector<double>, kTof2Channels> cardinal_hits;
    std::array<std::vector<double>, kSectorCount> sector_hits;
    std::array<bool, kTof2Channels> channel_has_any_valid{{false, false, false, false}};
    if (collect_points) {
      out.points_level.reserve(kTof2Channels * static_cast<std::size_t>(res * res));
    }

    // Without IMU attitude (when use_fallback_without_imu=false), restrict to middle 2 rows
    const int row_lo = has_attitude ? 0 : (res == 4 ? 1 : 2);
    const int row_hi = has_attitude ? (res - 1) : (res == 4 ? 2 : 5);

    for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
      if (!ch_online[ch]) {
        continue;
      }
      const double cy = kCosYaw[ch];
      const double sy = kSinYaw[ch];
      const std::size_t n_zones = static_cast<std::size_t>(res * res);

      for (std::size_t z_idx = 0; z_idx < n_zones; ++z_idx) {
        const std::uint16_t raw = frame.zones_mm[ch][z_idx];
        if (raw == kTof2ZoneInvalid) {
          continue;
        }
        channel_has_any_valid[ch] = true;
        if (raw == kTof2ZoneClear) {
          continue;
        }
        const double dist = static_cast<double>(raw) * 0.001;
        if (dist < cfg_.min_range || dist > cfg_.max_range) {
          continue;
        }

        int r = static_cast<int>(z_idx) / res;
        int c = static_cast<int>(z_idx) % res;
        if (cfg_.flip_vertical) {
          r = (res - 1) - r;
        }
        if (cfg_.flip_horizontal) {
          c = (res - 1) - c;
        }
        if (r < row_lo || r > row_hi) {
          continue;
        }

        // Sensor-frame unit ray (+x_s outward, +y_s left, +z_s up)
        // VL53L7CX measures perpendicular (Z-plane) or radial distance; using ray normalized vector
        const double ty = ((static_cast<double>(res - 1) * 0.5 - static_cast<double>(c)) / half_span) * half_tan;
        const double tz = ((static_cast<double>(res - 1) * 0.5 - static_cast<double>(r)) / half_span) * half_tan;
        const double inv_norm = 1.0 / std::sqrt(1.0 + ty * ty + tz * tz);
        const double sx = dist * inv_norm;
        const double sy_p = dist * ty * inv_norm;
        const double sz = dist * tz * inv_norm;

        // Rotate into body frame (+X front, +Y left, +Z up)
        const double bx = cy * sx - sy * sy_p;
        const double by = sy * sx + cy * sy_p;
        const double bz = sz;

        // Level by R = Ry(pitch) * Rx(roll)
        const double y1 = cr * by - sr * bz;
        const double z1 = sr * by + cr * bz;
        const double lx = cp * bx + sp * z1;
        const double ly = y1;
        const double lz = -sp * bx + cp * z1;

        const double half_beam =
            dist * std::tan(0.5 * cfg_.fov_rad / static_cast<double>(res)) * cfg_.beam_band_scale;
        const bool in_band =
            ((lz + half_beam) >= cfg_.z_min_body) && ((lz - half_beam) <= cfg_.z_max_body);
        if (collect_points) {
          out.points_level.push_back(Tof2Point3D{
              static_cast<float>(lx), static_cast<float>(ly), static_cast<float>(lz),
              static_cast<std::uint8_t>(ch), in_band});
        }
        if (!in_band) {
          continue;
        }

        const double horiz_d = std::hypot(lx, ly);
        if (horiz_d < cfg_.min_range || horiz_d > cfg_.max_range) {
          continue;
        }

        // Project onto this channel's cardinal axis (positive outward component)
        const double axial = cy * lx + sy * ly;
        if (axial >= cfg_.min_range) {
          cardinal_hits[ch].push_back(std::min(axial, cfg_.max_range));
        }

        // Assign to nearest 45-deg sector (0:0deg, 1:+45, 2:+90, 3:+135, 4:180, 5:-135, 6:-90, 7:-45)
        double ang = std::atan2(ly, lx);
        if (ang < 0.0) {
          ang += 6.283185307179586;
        }
        const std::size_t sector =
            static_cast<std::size_t>(std::floor((ang + 0.39269908169872414) / 0.7853981633974483)) %
            kSectorCount;
        sector_hits[sector].push_back(horiz_d);
      }
    }

    auto aggregateRobust = [this, max_f](std::vector<double>& hits) -> float {
      if (hits.empty()) {
        return max_f;
      }
      std::sort(hits.begin(), hits.end());
      if (cfg_.min_consistent_zones <= 1) {
        return static_cast<float>(hits.front());
      }
      if (static_cast<int>(hits.size()) < cfg_.min_consistent_zones) {
        // Isolated single-cell glitch: do not trigger false emergency braking
        return max_f;
      }
      // Return closest distance confirmed by at least (min_consistent_zones - 1) neighbors within tolerance
      const std::size_t span = static_cast<std::size_t>(cfg_.min_consistent_zones - 1);
      for (std::size_t i = 0; i + span < hits.size(); ++i) {
        if ((hits[i + span] - hits[i]) <= cfg_.cluster_tolerance_m) {
          return static_cast<float>(hits[i]);
        }
      }
      // Conservative fallback if >=2 hits exist at different depths: take 2nd smallest
      return static_cast<float>(hits[span]);
    };

    for (std::size_t ch = 0; ch < kTof2Channels; ++ch) {
      if (!ch_online[ch] || !channel_has_any_valid[ch]) {
        out.cardinal_ranges[ch] = nan_f;
      } else {
        out.cardinal_ranges[ch] = aggregateRobust(cardinal_hits[ch]);
      }
    }

    // Sector online rules: cardinal needs its sensor; diagonal needs both adjacent sensors online
    const std::array<bool, kSectorCount> sector_online{{
        ch_online[0] && channel_has_any_valid[0],                                            // 0: F
        ch_online[0] && ch_online[2] && channel_has_any_valid[0] && channel_has_any_valid[2],// 1: FL
        ch_online[2] && channel_has_any_valid[2],                                            // 2: L
        ch_online[1] && ch_online[2] && channel_has_any_valid[1] && channel_has_any_valid[2],// 3: BL
        ch_online[1] && channel_has_any_valid[1],                                            // 4: B
        ch_online[1] && ch_online[3] && channel_has_any_valid[1] && channel_has_any_valid[3],// 5: BR
        ch_online[3] && channel_has_any_valid[3],                                            // 6: R
        ch_online[0] && ch_online[3] && channel_has_any_valid[0] && channel_has_any_valid[3],// 7: FR
    }};

    for (std::size_t s = 0; s < kSectorCount; ++s) {
      if (!sector_online[s]) {
        out.sector_ranges[s] = nan_f;
      } else {
        out.sector_ranges[s] = aggregateRobust(sector_hits[s]);
      }
    }
    return out;
  }

 private:
  Tof2FilterConfig cfg_;
};

}  // namespace tof_velocity_guard
