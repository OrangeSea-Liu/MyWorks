#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>
#include <ros/ros.h>
#include <tof_velocity_guard/directional_limits.h>

class TofGuard
{
public:
  explicit TofGuard(ros::NodeHandle &nh)
      : enabled_(nh.param("tof/enabled", false)),
        stop_(nh.param("tof/stop_distance", 0.35)),
        speed_(nh.param("tof/max_horizontal_speed", 0.3)),
        acceleration_(nh.param("tof/max_horizontal_acceleration", 0.6)),
        timeout_(nh.param("tof/range_timeout", 0.2)),
        braking_gain_(nh.param("tof/braking_gain", 2.0)),
        braking_deceleration_(nh.param("tof/braking_deceleration", 0.3)),
        braking_delay_(nh.param("tof/braking_delay", 0.3)),
        use_sector_scan_(nh.param("tof/use_sector_scan", true))
  {
    if (!enabled_) return;
    const std::array<double, 7> config{{stop_, speed_, acceleration_, timeout_, braking_gain_,
                                       braking_deceleration_, braking_delay_}};
    if (!std::all_of(config.begin(), config.end(), [](double value) { return std::isfinite(value); }) ||
        stop_ <= 0.0 || speed_ <= 0.0 || acceleration_ <= 0.0 ||
        timeout_ <= 0.0 || braking_gain_ <= 0.0 || braking_deceleration_ <= 0.0 ||
        braking_delay_ < 0.0) {
      throw std::invalid_argument("Invalid px4ctrl ToF limits");
    }
    // Keep the modeled per-axis deceleration achievable when both axes need braking.
    braking_deceleration_ = std::min(braking_deceleration_, acceleration_ / std::sqrt(2.0));
    for (std::size_t i = 0; i < subscribers_.size(); ++i) {
      subscribers_[i] = nh.subscribe<sensor_msgs::Range>(
          tof_velocity_guard::kRangeTopics[i], 1,
          [this, i](const sensor_msgs::Range::ConstPtr &msg) { ranges_[i] = msg; });
    }
    if (use_sector_scan_) {
      sector_sub_ = nh.subscribe<sensor_msgs::LaserScan>(
          tof_velocity_guard::kSectorScanTopic, 1,
          [this](const sensor_msgs::LaserScan::ConstPtr &msg) { sector_scan_ = msg; });
    }
  }

  bool enabled() const { return enabled_; }

  Eigen::Vector2d limit(double yaw, const Eigen::Vector2d &measured,
                        const Eigen::Vector2d &feedforward_accel,
                        const Eigen::Vector2d &velocity_gain, Eigen::Vector2d &target_velocity) const
  {
    using namespace tof_velocity_guard;
    const ros::Time now = ros::Time::now();

    // Use heading-aligned horizontal axes so the ToF limits don't alter the vertical loop.
    const Eigen::Rotation2Dd to_body(-yaw);
    const Eigen::Vector2d body_velocity = to_body * measured;
    Eigen::Vector2d body_target = to_body * target_velocity;
    Eigen::Vector2d lower, upper;
    Eigen::Vector2d emergency_brake = Eigen::Vector2d::Zero();
    const std::array<Direction, 2> positive{{kFront, kLeft}};
    const std::array<Direction, 2> negative{{kRear, kRight}};
    for (int axis = 0; axis < 2; ++axis) {
      const double brake_forward = capForDirection(positive[axis], body_velocity(axis), now, upper(axis));
      const double brake_backward = capForDirection(negative[axis], -body_velocity(axis), now, lower(axis));
      emergency_brake(axis) = brake_backward - brake_forward;
      body_target(axis) = clamp(body_target(axis), -lower(axis), upper(axis));
    }
    const auto sector_constraints =
        use_sector_scan_
            ? buildSectorConstraints(sector_scan_, now, timeout_, stop_,
                                     braking_deceleration_, braking_delay_, speed_)
            : std::vector<HalfSpaceConstraint>{};
    if (!sector_constraints.empty()) {
      double tx = body_target(0);
      double ty = body_target(1);
      projectVelocityHalfSpaces(tx, ty, sector_constraints);
      body_target(0) = clamp(tx, -lower(0), upper(0));
      body_target(1) = clamp(ty, -lower(1), upper(1));
      // Check diagonal approach violation for emergency braking
      for (const auto &c : sector_constraints) {
        const double approach = body_velocity(0) * c.ux + body_velocity(1) * c.uy;
        if (approach > 0.0 && approach >= c.max_speed) {
          const double brake_mag =
              c.max_speed == 0.0 ? std::min(acceleration_, braking_gain_ * approach) : acceleration_;
          emergency_brake(0) -= brake_mag * c.ux;
          emergency_brake(1) -= brake_mag * c.uy;
        }
      }
    }
    const double target_speed = body_target.norm();
    if (target_speed > speed_)
      body_target *= speed_ / target_speed;
    target_velocity = to_body.inverse() * body_target;

    Eigen::Vector2d body_accel = emergency_brake;
    if (emergency_brake.squaredNorm() == 0.0) {
      body_accel = to_body * (feedforward_accel + velocity_gain.cwiseProduct(target_velocity - measured));
      for (int axis = 0; axis < 2; ++axis) {
        body_accel(axis) = limitAcceleration(body_accel(axis), body_velocity(axis),
                                             lower(axis), upper(axis), braking_gain_);
      }
      if (!sector_constraints.empty()) {
        double ax = body_accel(0);
        double ay = body_accel(1);
        limitAccelerationHalfSpaces(ax, ay, body_velocity(0), body_velocity(1),
                                    sector_constraints, braking_gain_);
        body_accel(0) = ax;
        body_accel(1) = ay;
      }
    }
    const double accel_norm = body_accel.norm();
    if (accel_norm > acceleration_)
      body_accel *= acceleration_ / accel_norm;
    return to_body.inverse() * body_accel;
  }

private:
  double capForDirection(tof_velocity_guard::Direction direction, double approach_speed,
                         const ros::Time &now, double &cap) const
  {
    using namespace tof_velocity_guard;
    const auto &measurement = ranges_[direction];
    double safe_speed = 0.0;
    if (isValidRange(measurement, now, timeout_)) {
      const double available_distance = measurement->range - stop_;
      const double delay = braking_delay_ + (now - measurement->header.stamp).toSec();
      safe_speed = brakingSpeed(available_distance, braking_deceleration_, delay);
    }
    if (approach_speed > 0.0 && approach_speed >= safe_speed) {
      cap = 0.0;
      // Fade the brake near rest if clearance is exhausted or the sensor is invalid.
      return safe_speed == 0.0 ? std::min(acceleration_, braking_gain_ * approach_speed) : acceleration_;
    }
    cap = std::min(safe_speed, speed_);
    return 0.0;
  }

  bool enabled_;
  double stop_, speed_, acceleration_, timeout_, braking_gain_;
  double braking_deceleration_, braking_delay_;
  bool use_sector_scan_;
  std::array<ros::Subscriber, 4> subscribers_;
  std::array<sensor_msgs::Range::ConstPtr, 4> ranges_;
  ros::Subscriber sector_sub_;
  sensor_msgs::LaserScan::ConstPtr sector_scan_;
};
