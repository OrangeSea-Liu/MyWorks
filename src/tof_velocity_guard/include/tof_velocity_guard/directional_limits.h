#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <ros/time.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Range.h>

namespace tof_velocity_guard {

enum Direction { kFront, kRear, kLeft, kRight };
enum class SpeedLimitProfile { Linear, Smoothstep };
constexpr std::array<const char*, 4> kRangeTopics{{
    "/tof/front", "/tof/rear", "/tof/left", "/tof/right"}};
constexpr const char* kSectorScanTopic = "/tof/sector_scan";

struct HalfSpaceConstraint {
  double ux;
  double uy;
  double max_speed;
};

inline double clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(upper, value));
}

inline bool isFresh(const ros::Time& stamp, const ros::Time& now, double timeout) {
  return !stamp.isZero() && stamp <= now && (now - stamp).toSec() <= timeout;
}

inline bool isValidRange(const sensor_msgs::Range::ConstPtr& measurement, const ros::Time& now,
                         double timeout) {
  return measurement && isFresh(measurement->header.stamp, now, timeout) &&
         std::isfinite(measurement->range) &&
         measurement->min_range <= measurement->range && measurement->range <= measurement->max_range;
}

inline double allowedSpeed(const sensor_msgs::Range::ConstPtr& measurement, const ros::Time& now,
                           double timeout, double stop, double slow, double max_speed,
                           SpeedLimitProfile profile = SpeedLimitProfile::Linear) {
  if (!isValidRange(measurement, now, timeout)) {
    return 0.0;
  }
  const double clearance = clamp((measurement->range - stop) / (slow - stop), 0.0, 1.0);
  if (profile == SpeedLimitProfile::Smoothstep) {
    // Zero slope at the stop and full-speed thresholds.
    return max_speed * clearance * clearance * (3.0 - 2.0 * clearance);
  }
  return max_speed * clearance;
}

inline double brakingSpeed(double distance, double deceleration, double delay) {
  if (distance <= 0.0) {
    return 0.0;
  }
  // Positive root of distance = speed * delay + speed² / (2 * deceleration).
  const double delay_speed = deceleration * delay;
  return 2.0 * deceleration * distance /
         (std::hypot(delay_speed, std::sqrt(2.0 * deceleration * distance)) + delay_speed);
}

inline double limitAcceleration(double requested, double measured, double negative_limit,
                                double positive_limit, double gain) {
  const double lower = gain * (-negative_limit - measured);
  const double upper = gain * (positive_limit - measured);
  return clamp(requested, lower, upper);
}

inline std::vector<HalfSpaceConstraint> buildSectorConstraints(
    const sensor_msgs::LaserScan::ConstPtr& scan, const ros::Time& now, double timeout,
    double stop_distance, double braking_deceleration, double braking_delay, double max_speed) {
  std::vector<HalfSpaceConstraint> out;
  if (!scan || !isFresh(scan->header.stamp, now, timeout) || scan->ranges.empty()) {
    return out;
  }
  const double delay = braking_delay + std::max(0.0, (now - scan->header.stamp).toSec());
  out.reserve(scan->ranges.size());
  for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
    const double angle = static_cast<double>(scan->angle_min) +
                         static_cast<double>(i) * static_cast<double>(scan->angle_increment);
    const float r = scan->ranges[i];
    double cap = 0.0;
    if (std::isfinite(r) && r >= scan->range_min && r <= scan->range_max) {
      cap = std::min(max_speed, brakingSpeed(static_cast<double>(r) - stop_distance,
                                             braking_deceleration, delay));
    }
    out.push_back(HalfSpaceConstraint{std::cos(angle), std::sin(angle), cap});
  }
  return out;
}

// Iterative projection of 2D horizontal velocity onto intersection of directional half-spaces
// (v . u_k <= max_speed_k). Preserves tangential sliding motion while blocking diagonal collisions.
inline void projectVelocityHalfSpaces(double& vx, double& vy,
                                      const std::vector<HalfSpaceConstraint>& constraints) {
  if (constraints.empty()) {
    return;
  }
  for (int iter = 0; iter < 6; ++iter) {
    bool violated = false;
    for (const auto& c : constraints) {
      const double proj = vx * c.ux + vy * c.uy;
      if (proj > c.max_speed + 1e-9) {
        const double excess = proj - c.max_speed;
        vx -= excess * c.ux;
        vy -= excess * c.uy;
        violated = true;
      }
    }
    if (!violated) {
      break;
    }
  }
}

// Project 2D horizontal acceleration onto directional safety half-spaces:
// a . u_k <= gain * (max_speed_k - v . u_k).
inline void limitAccelerationHalfSpaces(double& ax, double& ay, double vx, double vy,
                                        const std::vector<HalfSpaceConstraint>& constraints,
                                        double gain) {
  if (constraints.empty()) {
    return;
  }
  for (int iter = 0; iter < 6; ++iter) {
    bool violated = false;
    for (const auto& c : constraints) {
      const double v_proj = vx * c.ux + vy * c.uy;
      const double max_a = gain * (c.max_speed - v_proj);
      const double a_proj = ax * c.ux + ay * c.uy;
      if (a_proj > max_a + 1e-9) {
        const double excess = a_proj - max_a;
        ax -= excess * c.ux;
        ay -= excess * c.uy;
        violated = true;
      }
    }
    if (!violated) {
      break;
    }
  }
}

}  // namespace tof_velocity_guard
