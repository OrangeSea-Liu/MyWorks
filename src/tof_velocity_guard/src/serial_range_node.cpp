#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <regex>
#include <string>
#include <system_error>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <sensor_msgs/Range.h>
#include <tof_velocity_guard/tof2_protocol.h>

namespace {

using namespace tof_velocity_guard;

constexpr std::array<const char*, 4> kDirections{{"front", "rear", "left", "right"}};
constexpr std::size_t kMaxLineBytes = 80;
const std::regex kLegacyFrame(R"([ \t]*(?:-1|[0-9]{1,6})(?:[ \t]*,[ \t]*(?:-1|[0-9]{1,6})){3}[ \t\r]*)");
const std::regex kTof1Frame(
    R"(\$(TOF1,([0-9]{1,10}),([0-9]{1,10}),([0-9]{1,6}),([0-3]),([0-9]{1,6}),([0-3]),([0-9]{1,6}),([0-3]),([0-9]{1,6}),([0-3]))\*([0-9A-Fa-f]{4})\r?)");

std::uint16_t tofCrc(const std::string& payload) {
  return tofCrc16(reinterpret_cast<const std::uint8_t*>(payload.data()), payload.size());
}

using Distances = std::array<int, kDirections.size()>;

bool parseTof1(const std::string& line, Distances& distances_mm) {
  std::smatch fields;
  if (!std::regex_match(line, fields, kTof1Frame)) {
    ROS_WARN_THROTTLE(5.0, "Ignoring malformed TOF1 serial line");
    return false;
  }
  if (tofCrc(fields[1].str()) != std::stoul(fields[12].str(), nullptr, 16)) {
    ROS_WARN_THROTTLE(5.0, "Ignoring TOF1 frame with invalid CRC");
    return false;
  }
  constexpr auto max_counter = std::numeric_limits<std::uint32_t>::max();
  if (std::stoull(fields[2].str()) > max_counter || std::stoull(fields[3].str()) > max_counter) {
    ROS_WARN_THROTTLE(5.0, "Ignoring TOF1 frame with an out-of-range counter");
    return false;
  }

  for (std::size_t i = 0; i < distances_mm.size(); ++i) {
    const auto distance_field = 4 + 2 * i;
    distances_mm[i] = fields[distance_field + 1].str() == "0"
                          ? std::stoi(fields[distance_field].str()) : -1;
  }
  return true;
}

bool parseLegacyCsv(const std::string& line, Distances& distances_mm) {
  if (!std::regex_match(line, kLegacyFrame)) {
    ROS_WARN_THROTTLE(5.0, "Ignoring malformed legacy ToF serial line");
    return false;
  }
  std::size_t start = 0;
  for (std::size_t i = 0; i < distances_mm.size(); ++i) {
    distances_mm[i] = std::stoi(line.substr(start));
    if (i + 1 < distances_mm.size()) {
      start = line.find(',', start) + 1;
    }
  }
  return true;
}

speed_t serialSpeed(int baud) {
  switch (baud) {
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 576000: return B576000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 1152000: return B1152000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    case 2500000: return B2500000;
    case 3000000: return B3000000;
    case 3500000: return B3500000;
    case 4000000: return B4000000;
    default: return B0;
  }
}

[[noreturn]] void serialError(const char* operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}

class SerialPort {
 public:
  SerialPort(const std::string& port, speed_t speed) {
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      serialError("open");
    }
    try {
      termios attrs{};
      if (tcgetattr(fd_, &attrs) < 0) {
        serialError("tcgetattr");
      }
      cfmakeraw(&attrs);
      attrs.c_iflag &= ~(IXON | IXOFF | IXANY);
      attrs.c_cflag &= ~(CSTOPB | CRTSCTS);
      attrs.c_cflag |= CLOCAL | CREAD;
      if (cfsetispeed(&attrs, speed) < 0 || cfsetospeed(&attrs, speed) < 0 ||
          tcsetattr(fd_, TCSANOW, &attrs) < 0 || tcflush(fd_, TCIFLUSH) < 0) {
        serialError("configure serial port");
      }
    } catch (...) {
      ::close(fd_);
      throw;
    }
  }

  ~SerialPort() { ::close(fd_); }
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  ssize_t readSome(char* buffer, std::size_t capacity) const {
    pollfd event{fd_, POLLIN, 0};
    const int ready = ::poll(&event, 1, 100);
    if (ready == 0 || (ready < 0 && errno == EINTR)) {
      return 0;
    }
    if (ready < 0) {
      serialError("poll");
    }
    if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::system_error(std::make_error_code(std::errc::io_error), "serial device disconnected");
    }
    const ssize_t count = ::read(fd_, buffer, capacity);
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      return 0;
    }
    if (count < 0) {
      serialError("read");
    }
    if (count == 0) {
      throw std::system_error(std::make_error_code(std::errc::io_error), "serial device disconnected");
    }
    return count;
  }

 private:
  int fd_;
};

class AttitudeCache {
 public:
  void update(const sensor_msgs::Imu::ConstPtr& msg) {
    if (!msg) return;
    const auto& q = msg->orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
      return;
    }
    const double n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (n2 < 1e-6) {
      return;
    }
    double r = 0.0, p = 0.0;
    quaternionToRollPitch(q.x, q.y, q.z, q.w, r, p);
    std::lock_guard<std::mutex> lock(mutex_);
    roll_ = r;
    pitch_ = p;
    stamp_ = ros::Time::now();
    valid_ = true;
  }

  bool get(const ros::Time& now, double timeout_sec, double& roll, double& pitch) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!valid_ || (now - stamp_).toSec() > timeout_sec) {
      return false;
    }
    roll = roll_;
    pitch = pitch_;
    return true;
  }

 private:
  mutable std::mutex mutex_;
  double roll_ = 0.0;
  double pitch_ = 0.0;
  ros::Time stamp_;
  bool valid_ = false;
};

void publishRanges(const Distances& distances_mm, const std::array<ros::Publisher, 4>& publishers,
                   const std::array<std::string, 4>& frame_ids, sensor_msgs::Range message) {
  message.header.stamp = ros::Time::now();
  for (std::size_t i = 0; i < publishers.size(); ++i) {
    const int mm = distances_mm[i];
    message.header.frame_id = frame_ids[i];
    message.range = mm == -1 ? std::numeric_limits<float>::quiet_NaN() : mm / 1000.0f;
    publishers[i].publish(message);
  }
}

void publishTof2Cloud(const std::vector<Tof2Point3D>& points, const ros::Time& stamp,
                      const std::string& frame_id, ros::Publisher& pub) {
  sensor_msgs::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;

  const std::array<const char*, 4> names{{"x", "y", "z", "intensity"}};
  cloud.fields.resize(4);
  for (std::size_t i = 0; i < 4; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<std::uint32_t>(4 * i);
    cloud.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }

  cloud.data.resize(cloud.row_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const float vals[4] = {
        points[i].x, points[i].y, points[i].z,
        points[i].in_safety_band ? 255.0f : 40.0f,
    };
    std::memcpy(&cloud.data[i * 16], vals, 16);
  }
  pub.publish(cloud);
}

void publishTof2Output(const Tof2SafetyOutput& out, const std::array<ros::Publisher, 4>& range_pubs,
                       const std::array<std::string, 4>& frame_ids, sensor_msgs::Range range_msg,
                       ros::Publisher& sector_pub, ros::Publisher& cloud_pub,
                       const std::string& body_frame) {
  const ros::Time now = ros::Time::now();
  range_msg.header.stamp = now;
  for (std::size_t i = 0; i < range_pubs.size(); ++i) {
    range_msg.header.frame_id = frame_ids[i];
    range_msg.range = out.cardinal_ranges[i];
    range_pubs[i].publish(range_msg);
  }

  sensor_msgs::LaserScan scan;
  scan.header.stamp = now;
  scan.header.frame_id = body_frame;
  scan.angle_min = 0.0f;
  scan.angle_increment = 0.7853981633974483f;  // 45 deg
  scan.angle_max = scan.angle_min + static_cast<float>(kSectorCount - 1) * scan.angle_increment;
  scan.range_min = range_msg.min_range;
  scan.range_max = range_msg.max_range;
  scan.ranges.assign(out.sector_ranges.begin(), out.sector_ranges.end());
  sector_pub.publish(scan);

  if (cloud_pub.getNumSubscribers() > 0) {
    publishTof2Cloud(out.points_level, now, body_frame, cloud_pub);
  }
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "tof");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  const auto port = private_nh.param<std::string>("port", "/dev/ttyUSB0");
  const auto protocol = private_nh.param<std::string>("protocol", "tof1");
  const bool is_tof2 = (protocol == "tof2");
  const int baud = private_nh.param("baud", is_tof2 ? 460800 : 115200);
  const auto min_range = private_nh.param("min_range", 0.03);
  const auto max_range = private_nh.param("max_range", is_tof2 ? 3.5 : 2.0);
  const auto field_of_view = private_nh.param("field_of_view", is_tof2 ? 1.0472 : 0.44);
  const auto body_frame = private_nh.param<std::string>("body_frame", "base_link");
  const auto imu_topic = private_nh.param<std::string>("imu_topic", "/mavros/imu/data");
  const auto imu_timeout = private_nh.param("imu_timeout", 0.5);
  const speed_t speed = serialSpeed(baud);

  if (protocol != "tof1" && protocol != "legacy_csv" && protocol != "tof2") {
    ROS_FATAL("Unsupported ToF serial protocol: %s", protocol.c_str());
    return 1;
  }
  if (speed == B0) {
    ROS_FATAL("Unsupported serial baud rate: %d", baud);
    return 1;
  }
  if (!(std::isfinite(min_range) && std::isfinite(max_range) &&
        0.0 <= min_range && min_range < max_range &&
        0.0 < field_of_view && field_of_view <= std::acos(-1.0))) {
    ROS_FATAL("Invalid ToF range or field of view parameters");
    return 1;
  }

  Tof2FilterConfig filter_cfg;
  filter_cfg.min_range = min_range;
  filter_cfg.max_range = max_range;
  filter_cfg.fov_rad = field_of_view;
  filter_cfg.z_min_body = private_nh.param("z_min_body", -0.35);
  filter_cfg.z_max_body = private_nh.param("z_max_body", 0.35);
  filter_cfg.beam_band_scale = private_nh.param("beam_band_scale", 0.65);
  filter_cfg.min_consistent_zones = private_nh.param("min_consistent_zones", 2);
  filter_cfg.cluster_tolerance_m = private_nh.param("cluster_tolerance_m", 0.20);
  filter_cfg.flip_vertical = private_nh.param("flip_vertical", false);
  filter_cfg.flip_horizontal = private_nh.param("flip_horizontal", false);
  filter_cfg.use_fallback_without_imu = private_nh.param("use_fallback_without_imu", true);
  const Tof2SafetyFilter tof2_filter(filter_cfg);

  std::array<ros::Publisher, 4> publishers;
  std::array<std::string, 4> frame_ids;
  for (std::size_t i = 0; i < kDirections.size(); ++i) {
    const std::string direction = kDirections[i];
    publishers[i] = private_nh.advertise<sensor_msgs::Range>(direction, 10);
    frame_ids[i] = private_nh.param(direction + "_frame", "tof_" + direction);
  }
  ros::Publisher sector_pub;
  ros::Publisher cloud_pub;
  AttitudeCache attitude_cache;
  ros::Subscriber imu_sub;
  ros::AsyncSpinner spinner(1);

  if (is_tof2) {
    sector_pub = private_nh.advertise<sensor_msgs::LaserScan>("sector_scan", 10);
    cloud_pub = private_nh.advertise<sensor_msgs::PointCloud2>("cloud", 2);
    if (!imu_topic.empty()) {
      imu_sub = nh.subscribe<sensor_msgs::Imu>(
          imu_topic, 20, [&attitude_cache](const sensor_msgs::Imu::ConstPtr& msg) {
            attitude_cache.update(msg);
          });
    }
    spinner.start();
  }

  sensor_msgs::Range message;
  message.radiation_type = sensor_msgs::Range::INFRARED;
  message.min_range = static_cast<float>(min_range);
  message.max_range = static_cast<float>(max_range);
  message.field_of_view = static_cast<float>(field_of_view);

  while (ros::ok()) {
    try {
      const SerialPort serial(port, speed);
      ROS_INFO("Reading ToF ranges from %s at %d baud (%s)", port.c_str(), baud, protocol.c_str());

      if (is_tof2) {
        Tof2StreamParser parser;
        std::array<char, 1024> bytes;
        std::vector<Tof2Frame> frames;
        std::size_t last_crc_err = 0u;
        bool warned_no_imu = false;
        while (ros::ok()) {
          const ssize_t count = serial.readSome(bytes.data(), bytes.size());
          if (count <= 0) {
            continue;
          }
          frames.clear();
          parser.feedBytes(reinterpret_cast<const std::uint8_t*>(bytes.data()),
                           static_cast<std::size_t>(count), frames);
          if (parser.crcErrors() > last_crc_err) {
            last_crc_err = parser.crcErrors();
            ROS_WARN_THROTTLE(5.0, "TOF2 serial CRC mismatch count=%zu", last_crc_err);
          }
          for (const auto& frame : frames) {
            double roll = 0.0, pitch = 0.0;
            const bool has_att = attitude_cache.get(ros::Time::now(), imu_timeout, roll, pitch);
            if (!has_att && !warned_no_imu) {
              warned_no_imu = true;
              ROS_WARN("TOF2 IMU (%s) unavailable: degrading safely to STM32 middle-row fallback",
                       imu_topic.c_str());
            } else if (has_att && warned_no_imu) {
              warned_no_imu = false;
              ROS_INFO("TOF2 IMU (%s) online: attitude-compensated 8-sector filtering active",
                       imu_topic.c_str());
            }
            const bool need_cloud = (cloud_pub.getNumSubscribers() > 0);
            const Tof2SafetyOutput out = tof2_filter.process(frame, has_att, roll, pitch, need_cloud);
            publishTof2Output(out, publishers, frame_ids, message, sector_pub, cloud_pub, body_frame);
          }
        }
      } else {
        const auto parse = protocol == "tof1" ? parseTof1 : parseLegacyCsv;
        std::string line;
        line.reserve(kMaxLineBytes);
        bool discard = false;
        std::array<char, 1024> bytes;
        while (ros::ok()) {
          const ssize_t count = serial.readSome(bytes.data(), bytes.size());
          for (ssize_t i = 0; i < count; ++i) {
            const char byte = bytes[i];
            if (byte == '\n') {
              if (!discard) {
                Distances distances_mm;
                if (parse(line, distances_mm)) {
                  publishRanges(distances_mm, publishers, frame_ids, message);
                }
              }
              line.clear();
              discard = false;
            } else if (!discard) {
              if (line.size() == kMaxLineBytes) {
                line.clear();
                discard = true;
              } else {
                line.push_back(byte);
              }
            }
          }
        }
      }
    } catch (const std::system_error& error) {
      ROS_WARN_THROTTLE(5.0, "ToF serial error on %s: %s", port.c_str(), error.what());
    }
    if (ros::ok()) {
      ros::WallDuration(1.0).sleep();
    }
  }
  return 0;
}
